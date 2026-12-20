# 용적식 압축기. 체적 효율로 흡입량을 정하고 폴리트로픽 일 또는 등엔트로피 효율로 축을 연결한다.
struct DisplacementCompressorCurve
    isentropic::Bool
    exponent::Float64
    isentropic_efficiency::Float64
    mechanical_efficiency::Float64
    volumetric_efficiency::Float64
    displacement_m3_rad::Float64
    nominal_mass_per_rad::Float64
    pressure_ratio::Float64
    inlet_pressure_Pa::Float64
    inlet_temperature_K::Float64
    relative_humidity::Float64
    ratios::Vector{Float64}
    speeds_rad_s::Vector{Float64}
    volumetric_table::Matrix{Float64}
    isentropic_table::Matrix{Float64}
    checked::Bool
end

function machine_map_table(values, name, rows, columns)
    if values isa AbstractVector
        if length(values) != rows || !all(row -> row isa AbstractVector && length(row) == columns, values)
            throw(ArgumentError("$name must have $rows rows and $columns columns"))
        end
        values = [liquid_parameter(values[i][j], name) for i in 1:rows, j in 1:columns]
    end
    if !isa(values, AbstractMatrix)
        throw(ArgumentError("$name must be a matrix or nested vectors"))
    end
    return displacement_machine_table(values, name, rows, columns)
end

function compressor_table(values, name, rows, columns)
    table = machine_map_table(values, name, rows, columns)
    if minimum(table) <= 0 || maximum(table) > 1
        throw(ArgumentError("$name entries must be in (0,1]"))
    end
    return table
end

function DisplacementCompressorCurve(; thermodynamic_model=:polytropic, polytropic_exponent=1.2,
        isentropic_efficiency=0.65, mechanical_efficiency=0.9, nominal_volumetric_efficiency=0.95,
        displacement_spec=:displacement, displacement_m3_rad=130e-6 / (2π), nominal_mass_flow_kg_s=0.01,
        nominal_speed_rad_s=1000 * RPM_TO_RAD_S, nominal_pressure_ratio=5, inlet_pressure_Pa=101325,
        inlet_temperature_K=293.15, inlet_relative_humidity=0.5, pressure_ratios=(), speeds_rad_s=(),
        volumetric_table=(), isentropic_table=(), model=:checked)
    isentropic = liquid_choice(thermodynamic_model, :thermodynamic_model, (:polytropic, :isentropic)) === :isentropic
    exponent = positive_liquid_parameter(polytropic_exponent, :polytropic_exponent)
    ratio = positive_liquid_parameter(nominal_pressure_ratio, :nominal_pressure_ratio)
    humidity = liquid_parameter(inlet_relative_humidity, :inlet_relative_humidity)
    if exponent <= 1 || ratio <= 1
        throw(ArgumentError("polytropic_exponent and nominal_pressure_ratio must exceed one"))
    end
    if humidity < 0 || humidity > 1
        throw(ArgumentError("inlet_relative_humidity must be in [0,1]"))
    end
    eta = turbine_efficiency(isentropic_efficiency, :isentropic_efficiency)
    mech = turbine_efficiency(mechanical_efficiency, :mechanical_efficiency)
    vol = turbine_efficiency(nominal_volumetric_efficiency, :nominal_volumetric_efficiency)
    specification = liquid_choice(displacement_spec, :displacement_spec, (:displacement, :flow_speed))
    capacity = positive_liquid_parameter(displacement_m3_rad, :displacement_m3_rad)
    mass = positive_liquid_parameter(nominal_mass_flow_kg_s, :nominal_mass_flow_kg_s)
    speed = positive_liquid_parameter(nominal_speed_rad_s, :nominal_speed_rad_s)
    nominal = specification === :flow_speed ? mass / (speed * vol) : 0.0
    pressure = positive_liquid_parameter(inlet_pressure_Pa, :inlet_pressure_Pa)
    temperature = positive_liquid_parameter(inlet_temperature_K, :inlet_temperature_K)
    if all(isempty, (pressure_ratios, speeds_rad_s, volumetric_table, isentropic_table))
        ratios, speeds, volumetric, thermal = Float64[], Float64[], zeros(0, 0), zeros(0, 0)
    else
        ratios = displacement_machine_grid(pressure_ratios, :pressure_ratios)
        speeds = displacement_machine_grid(speeds_rad_s, :speeds_rad_s)
        volumetric = compressor_table(volumetric_table, :volumetric_table, length(ratios), length(speeds))
        if isentropic || !isempty(isentropic_table)
            thermal = compressor_table(isentropic_table, :isentropic_table, length(ratios), length(speeds))
        else
            thermal = zeros(0, 0)
        end
    end
    checked = liquid_choice(model, :model, (:checked, :simscape_r2026a)) === :checked
    return DisplacementCompressorCurve(isentropic, exponent, eta, mech, vol, capacity, nominal, ratio,
        pressure, temperature, humidity, ratios, speeds, volumetric, thermal, checked)
end

# 공칭 조건의 상태 반전은 부품을 만들 때만 한다. 포화선과 표 끝에 있어도 도함수가 필요 없다.
function compressor_nominal_root(f, low, high)
    lower, upper = f(low), f(high)
    if lower > 0 || upper < 0 || !isfinite(lower) || !isfinite(upper)
        throw(ArgumentError("compressor nominal state is outside the property table"))
    end
    for _ in 1:64
        middle = (low + high) / 2
        if f(middle) > 0
            high = middle
        else
            low = middle
        end
    end
    return (low + high) / 2
end

function compressor_nominal(gas::GasProperties, curve, needs_ratio)
    ratio = curve.pressure_ratio
    t = curve.inlet_temperature_K
    v = 1 / gas_density(gas, t, curve.inlet_pressure_Pa)
    exponent = specific_gas_constant(gas.model) / gas_specific_heat(gas)
    return v, ratio / (1 + (ratio^exponent - 1) / curve.isentropic_efficiency)
end

function compressor_nominal(air::MoistAirProperties, curve, needs_ratio)
    p = curve.inlet_pressure_Pa
    t = curve.inlet_temperature_K
    x = moist_air_specific_humidity(air, p, t, :relative_humidity, curve.relative_humidity)
    v = moist_air_gas_constant(air, x) * t / p
    if !needs_ratio
        return v, 1.0
    end
    pb = p * curve.pressure_ratio
    upper = air.maximum_temperature_K
    ideal = compressor_nominal_root(z -> moist_air_isentropic_difference(air, p, t, pb, z, x), t, upper)
    h(z) = moist_air_enthalpy(air, z, x)
    target = h(t) + (h(ideal) - h(t)) / curve.isentropic_efficiency
    outlet = compressor_nominal_root(z -> h(z) - target, t, upper)
    return v, curve.pressure_ratio * t / outlet
end

function compressor_nominal(fluid::TwoPhaseFluid, curve, needs_ratio)
    p = curve.inlet_pressure_Pa
    u = two_phase_initial_energy(fluid, p, :temperature, curve.inlet_temperature_K)
    v = two_phase_state_volume(fluid, u, p)
    if !needs_ratio
        return v, 1.0
    end
    lower = fluid.minimum_internal_energy_J_kg
    upper = fluid.maximum_internal_energy_J_kg
    pb = p * curve.pressure_ratio
    entropy = two_phase_state_entropy(fluid, u, p)
    ideal = compressor_nominal_root(z -> two_phase_state_entropy(fluid, z, pb) - entropy, lower, upper)
    h(z) = z + pb * two_phase_state_volume(fluid, z, pb)
    inlet = u + p * v
    target = inlet + (h(ideal) - inlet) / curve.isentropic_efficiency
    outlet = compressor_nominal_root(z -> h(z) - target, lower, upper)
    return v, v / two_phase_state_volume(fluid, outlet, pb)
end

function compressor_parameters(fluid, curve)
    needs_ratio = curve.isentropic && isempty(curve.ratios)
    capacity = curve.displacement_m3_rad
    ratio = curve.pressure_ratio^(1 / curve.exponent)
    if needs_ratio || curve.nominal_mass_per_rad > 0
        volume, nominal = compressor_nominal(fluid, curve, needs_ratio)
        if needs_ratio
            ratio = nominal
        end
        if curve.nominal_mass_per_rad > 0
            capacity = curve.nominal_mass_per_rad * volume
        end
    end
    if ratio <= 1 || !isfinite(ratio) || !isfinite(capacity) || capacity <= 0
        throw(ArgumentError("compressor nominal displacement or compression ratio is invalid"))
    end
    return capacity, (1 - curve.volumetric_efficiency) / (ratio - 1)
end

abstract type DisplacementCompressor <: Component end
is_linear(::DisplacementCompressor) = false

@inline function compressor_performance(c, pressure, ratio, speed, flow, vin, vout, hin, htarget)
    curve = c.curve
    eta = curve.isentropic_efficiency
    if isempty(curve.ratios)
        compression = curve.isentropic ? vin / vout : exp(log(ratio) / curve.exponent)
        volumetric = 1 + c.clearance * (1 - compression)
    else
        volumetric = displacement_table_lookup(curve.ratios, curve.speeds_rad_s, curve.volumetric_table, ratio, speed)
        if curve.isentropic
            eta = displacement_table_lookup(curve.ratios, curve.speeds_rad_s, curve.isentropic_table, ratio, speed)
        end
    end
    volume = c.displacement_m3_rad * volumetric
    mass = flow - speed * volume / vin
    if curve.isentropic
        rise = (htarget - hin) / eta
        work = rise * volume / vin
    else
        # 폴리트로픽 축일과 실제 유체에 전달된 전엔탈피 차이는 열교환 때문에 다르다.
        rise = htarget - hin
        alpha = (curve.exponent - 1) / curve.exponent
        work = pressure * volume * (exp(alpha * log(ratio)) - 1) / alpha
    end
    return mass, rise, flow * rise, work / curve.mechanical_efficiency
end

validate_compressor_state(::DisplacementCompressor, view, point) = nothing

function component_outputs!(outputs, c::DisplacementCompressor, view, point, mode)
    validate_compressor_state(c, view, point)
    if c.curve.checked
        n = length(port_domains(c))
        pa = across(point, view, 1)
        pb = across(point, view, n ÷ 2)
        speed = across(point, view, n - 1) - across(point, view, n)
        flow = internal(point, view, 1)
        if speed < 0 || flow < -1e-12 || pb < pa * (1 - 1e-12)
            throw(DomainError((pa, pb, speed, flow), "compressor requires forward rotation, flow and pressure rise"))
        end
    end
    return nothing
end

"""
    PositiveDisplacementCompressorG(; displacement_m3_rad=130e-6 / (2π), thermodynamic_model=:polytropic, ...)

기체 용적식 압축기. A는 흡입, B는 토출, R은 회전축, C는 케이스다.
공칭 체적 효율 또는 압력비·각속도 표로 회전당 유체 유입량을 계산한다.
"""
struct PositiveDisplacementCompressorG <: DisplacementCompressor
    curve::DisplacementCompressorCurve
    area_a_m2::Float64
    area_b_m2::Float64
    gas::GasProperties
    displacement_m3_rad::Float64
    clearance::Float64
end

function PositiveDisplacementCompressorG(; area_A_m2=0.01, area_B_m2=0.01, kwargs...)
    area_a = positive_area_parameter(area_A_m2, :area_A_m2)
    area_b = positive_area_parameter(area_B_m2, :area_B_m2)
    curve = DisplacementCompressorCurve(; kwargs...)
    gas = DEFAULT_GAS
    return PositiveDisplacementCompressorG(curve, area_a, area_b, gas, compressor_parameters(gas, curve)...)
end

function with_domain_parameters(c::PositiveDisplacementCompressorG, ports)
    return PositiveDisplacementCompressorG(c.curve, c.area_a_m2, c.area_b_m2, ports[1],
        compressor_parameters(ports[1], c.curve)...)
end

port_domains(::PositiveDisplacementCompressorG) = (GAS_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::PositiveDisplacementCompressorG) = (GAS_TWO_PORT_SUFFIXES..., "", "")
component_internals(::PositiveDisplacementCompressorG) = 7
initial_internals(c::PositiveDisplacementCompressorG) = push!(gas_two_port_start(c.gas), c.gas.atmospheric_temperature_K)

function limit_newton_step!(c::PositiveDisplacementCompressorG, view, point, step)
    limit_gas_two_port_step!(step, c.gas, view)
    clip_newton_step!(step, view.internals[7], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

function evaluate!(residual, jacobian, c::PositiveDisplacementCompressorG, view, point, mode)
    add_gas_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(6), Val(7))
    values = seed_duals(gas_local_values(point, view, Val(6), Val(7)))
    pa, ta, pb, tb, rotor, casing, flow, phi_a, phi_b, total, out_a, out_b, inlet = values
    ratio = pb / pa
    curve = c.curve
    gas = c.gas
    cp = gas_specific_heat(gas)
    exponent = curve.isentropic ? specific_gas_constant(gas.model) / cp : (curve.exponent - 1) / curve.exponent
    target = inlet * exp(log(ratio) * exponent)
    hin = turbine_gas_total(gas, pa, inlet, flow, c.area_a_m2)
    htarget = turbine_gas_total(gas, pb, target, flow, c.area_b_m2)
    vin = 1 / gas_density(gas, inlet, pa)
    vout = 1 / gas_density(gas, out_b, pb)
    mass, rise, power, torque = compressor_performance(c, pa, ratio, rotor - casing, flow, vin, vout,
        hin, htarget)
    incoming = (hin + rise - total) / cp
    convection = gas_two_port_convection(gas, c.area_a_m2, c.area_b_m2,
        (pa, ta, pb, tb, flow, phi_a, phi_b, total, out_a, out_b))
    equations = (mass, phi_a + phi_b + power, convection..., incoming)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return centrifugal_shaft!(residual, jacobian, view, 5, columns, torque)
end

"""
    PositiveDisplacementCompressorMA(; displacement_m3_rad=130e-6 / (2π), thermodynamic_model=:polytropic, ...)

습공기 용적식 압축기. A는 흡입, B는 토출, R은 회전축, C는 케이스다.
공칭 체적 효율 또는 압력비·각속도 표로 회전당 유체 유입량을 계산한다.
"""
struct PositiveDisplacementCompressorMA <: DisplacementCompressor
    curve::DisplacementCompressorCurve
    area_a_m2::Float64
    area_b_m2::Float64
    air::MoistAirProperties
    displacement_m3_rad::Float64
    clearance::Float64
end

function PositiveDisplacementCompressorMA(; area_A_m2=0.01, area_B_m2=0.01, kwargs...)
    area_a = positive_area_parameter(area_A_m2, :area_A_m2)
    area_b = positive_area_parameter(area_B_m2, :area_B_m2)
    curve = DisplacementCompressorCurve(; kwargs...)
    air = DEFAULT_MOIST_AIR
    return PositiveDisplacementCompressorMA(curve, area_a, area_b, air, compressor_parameters(air, curve)...)
end

function with_domain_parameters(c::PositiveDisplacementCompressorMA, ports)
    return PositiveDisplacementCompressorMA(c.curve, c.area_a_m2, c.area_b_m2, ports[1],
        compressor_parameters(ports[1], c.curve)...)
end

port_domains(::PositiveDisplacementCompressorMA) = (MOIST_AIR_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::PositiveDisplacementCompressorMA) = (MOIST_AIR_TWO_PORT_SUFFIXES..., "", "")
component_internals(::PositiveDisplacementCompressorMA) = 9
initial_internals(c::PositiveDisplacementCompressorMA) = moist_air_source_start(c.air, 9)

function limit_newton_step!(c::PositiveDisplacementCompressorMA, view, point, step)
    limit_moist_air_source_step!(step, c.air, view, 9)
    return nothing
end

function evaluate!(residual, jacobian, c::PositiveDisplacementCompressorMA, view, point, mode)
    add_moist_air_source_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(8), Val(9))
    values = seed_duals(gas_local_values(point, view, Val(8), Val(9)))
    pa, ta, xa, pb, tb, xb, rotor, casing, flow, phi_a, phi_b, vapor, total, humidity, inlet, outlet, ideal = values
    air = c.air
    ratio = pb / pa
    scale = moist_air_enthalpy_scale(air)
    gas = moist_air_gas_constant(air, humidity)
    if c.curve.isentropic
        condition = moist_air_isentropic_difference(air, pa, inlet, pb, ideal, humidity)
    else
        exponent = (c.curve.exponent - 1) / c.curve.exponent
        condition = ideal - inlet * exp(log(ratio) * exponent)
    end
    hin = moist_air_inner_total_enthalpy(air, pa, inlet, humidity, flow, c.area_a_m2)
    hout = moist_air_inner_total_enthalpy(air, pb, outlet, humidity, flow, c.area_b_m2)
    htarget = moist_air_inner_total_enthalpy(air, pb, ideal, humidity, flow, c.area_b_m2)
    mass, rise, power, torque = compressor_performance(c, pa, ratio, rotor - casing, flow, gas * inlet / pa,
        gas * outlet / pb, hin, htarget)
    incoming = (hin + rise - total) / scale
    outgoing = (hout - total) / scale
    a = moist_air_port_convection(air, c.area_a_m2, pa, ta, xa, flow, phi_a, vapor, total, humidity)
    b = moist_air_port_convection(air, c.area_b_m2, pb, tb, xb, -flow, phi_b, -vapor, total, humidity)
    equations = (mass, phi_a + phi_b + power, a..., b..., incoming, outgoing, condition)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return centrifugal_shaft!(residual, jacobian, view, 7, columns, torque)
end

"""
    PositiveDisplacementCompressor2P(; displacement_m3_rad=130e-6 / (2π), thermodynamic_model=:polytropic, ...)

2상 유체 용적식 압축기. A는 흡입, B는 토출, R은 회전축, C는 케이스다.
공칭 체적 효율 또는 압력비·각속도 표로 회전당 유체 유입량을 계산한다.
"""
struct PositiveDisplacementCompressor2P <: DisplacementCompressor
    curve::DisplacementCompressorCurve
    area_a_m2::Float64
    area_b_m2::Float64
    fluid::TwoPhaseFluid
    displacement_m3_rad::Float64
    clearance::Float64
end

function PositiveDisplacementCompressor2P(; area_A_m2=0.01, area_B_m2=0.01, inlet_temperature_K=373.15, kwargs...)
    area_a = positive_area_parameter(area_A_m2, :area_A_m2)
    area_b = positive_area_parameter(area_B_m2, :area_B_m2)
    curve = DisplacementCompressorCurve(; inlet_temperature_K, kwargs...)
    fluid = DEFAULT_TWO_PHASE_FLUID
    return PositiveDisplacementCompressor2P(curve, area_a, area_b, fluid, compressor_parameters(fluid, curve)...)
end

function with_domain_parameters(c::PositiveDisplacementCompressor2P, ports)
    return PositiveDisplacementCompressor2P(c.curve, c.area_a_m2, c.area_b_m2, ports[1],
        compressor_parameters(ports[1], c.curve)...)
end

port_domains(::PositiveDisplacementCompressor2P) = (TWO_PHASE_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::PositiveDisplacementCompressor2P) = (TWO_PHASE_TWO_PORT_SUFFIXES..., "", "")
component_internals(::PositiveDisplacementCompressor2P) = 7

function limit_newton_step!(c::PositiveDisplacementCompressor2P, view, point, step)
    limit_two_phase_source_step!(step, view, 7)
    return nothing
end

function initial_internals(c::PositiveDisplacementCompressor2P)
    p = c.fluid.atmospheric_pressure_Pa
    vapor = two_phase_energy_from_unorm(c.fluid, 1.1, p)
    total = vapor + p * two_phase_state_volume(c.fluid, vapor, p)
    return [0.0, 0.0, 0.0, total, vapor, vapor, vapor]
end

@inline function compressor_temperature(fluid, u, p)
    # 포화선 안에서 온도의 에너지 미분은 0이다. 반복 중에만 증기 쪽 첫 기울기를 연장한다.
    vapor = two_phase_saturation_energies(fluid, p)[2]
    unorm = 1 + (u - vapor) / (fluid.maximum_internal_energy_J_kg - vapor)
    first_vapor = length(fluid.unorm_liquid) + 1
    values = @view fluid.temperature_K[first_vapor:end, :]
    return two_phase_bilinear(fluid.unorm_vapor, fluid.pressures_Pa, values, unorm, p)
end

function validate_compressor_state(c::PositiveDisplacementCompressor2P, view, point)
    for (port, index) in ((1, 5), (3, 6))
        p = across(point, view, port)
        energy = internal(point, view, index)
        if energy < two_phase_saturation_energies(c.fluid, p)[2] || energy > c.fluid.maximum_internal_energy_J_kg
            throw(DomainError((p, energy), "compressor inlet and outlet must lie in the vapor region"))
        end
    end
    return nothing
end

function evaluate!(residual, jacobian, c::PositiveDisplacementCompressor2P, view, point, mode)
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(6), Val(7))
    values = seed_duals(gas_local_values(point, view, Val(6), Val(7)))
    pa, ua, pb, ub, rotor, casing, flow, phi_a, phi_b, total, inlet, outlet, ideal = values
    fluid = c.fluid
    ratio = pb / pa
    if c.curve.isentropic
        condition = (two_phase_state_entropy(fluid, ideal, pb) -
            two_phase_state_entropy(fluid, inlet, pa)) * TWO_PHASE_ENTROPY_ROW_SCALE_K
    else
        exponent = (c.curve.exponent - 1) / c.curve.exponent
        target = compressor_temperature(fluid, inlet, pa) * exp(log(ratio) * exponent)
        condition = (compressor_temperature(fluid, ideal, pb) - target) * 1000
    end
    vin = two_phase_state_volume(fluid, inlet, pa)
    vout = two_phase_state_volume(fluid, outlet, pb)
    hin = two_phase_total_enthalpy(fluid, inlet, pa, flow, c.area_a_m2)
    hout = two_phase_total_enthalpy(fluid, outlet, pb, flow, c.area_b_m2)
    htarget = two_phase_total_enthalpy(fluid, ideal, pb, flow, c.area_b_m2)
    mass, rise, power, torque = compressor_performance(c, pa, ratio, rotor - casing, flow, vin, vout,
        hin, htarget)
    a = two_phase_port_convection(fluid, c.area_a_m2, pa, ua, flow, phi_a, total)
    b = two_phase_port_convection(fluid, c.area_b_m2, pb, ub, -flow, phi_b, total)
    equations = (mass, phi_a + phi_b + power, a, b, hin + rise - total, hout - total, condition)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return centrifugal_shaft!(residual, jacobian, view, 5, columns, torque)
end

const PD_COMPRESSOR_KEYS = (area_A=:area_A_m2, area_B=:area_B_m2, v_disp=:displacement_m3_rad,
    dispSpec=:displacement_spec, mdot_nom=:nominal_mass_flow_kg_s, omega_nom=:nominal_speed_rad_s,
    thermodynamicModelSpec=:thermodynamic_model, n=:polytropic_exponent, eta_isen=:isentropic_efficiency,
    mechanical_efficiency=:mechanical_efficiency, eta_vol_nom=:nominal_volumetric_efficiency,
    pr_nom=:nominal_pressure_ratio, pr_TLU=:pressure_ratios, omega_TLU=:speeds_rad_s, eta_vol_TLU=:volumetric_table,
    eta_isen_TLU=:isentropic_table, model=:model)
const PD_COMPRESSOR_DRY_KEYS = merge(PD_COMPRESSOR_KEYS, (p_in_nom=:inlet_pressure_Pa, T_in_nom=:inlet_temperature_K))
const PD_COMPRESSOR_MA_KEYS = merge(PD_COMPRESSOR_KEYS, (p_in_nominal=:inlet_pressure_Pa,
    T_in_nominal=:inlet_temperature_K, RH_in_nominal=:inlet_relative_humidity))
const PD_COMPRESSOR_SYMBOLS = (:displacement_spec, :thermodynamic_model, :model)
register_network_component!("pd_compressor_g", PositiveDisplacementCompressorG, PD_COMPRESSOR_DRY_KEYS;
    symbol_keywords=PD_COMPRESSOR_SYMBOLS)
register_network_component!("pd_compressor_ma", PositiveDisplacementCompressorMA, PD_COMPRESSOR_MA_KEYS;
    symbol_keywords=PD_COMPRESSOR_SYMBOLS)
register_network_component!("pd_compressor_2p", PositiveDisplacementCompressor2P, PD_COMPRESSOR_DRY_KEYS;
    symbol_keywords=PD_COMPRESSOR_SYMBOLS)
