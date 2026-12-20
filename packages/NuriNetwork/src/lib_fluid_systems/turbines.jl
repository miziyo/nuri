# 터빈. 보정 유량을 실제 유량으로 환산하고 전엔탈피 강하를 회전축에 전달한다.
struct TurbineMap
    pressure_ratio::Float64
    mass_flow_kg_s::Float64
    efficiency::Float64
    flow_ratios::Vector{Float64}
    flows_kg_s::Vector{Float64}
    efficiency_ratios::Vector{Float64}
    efficiencies::Vector{Float64}
    mechanical_efficiency::Float64
    reference_temperature_K::Float64
    reference_pressure_Pa::Float64
    relative_humidity::Float64
    variable_nozzle::Bool
    minimum_opening::Float64
    maximum_opening::Float64
    checked::Bool
end

function turbine_efficiency(value, name)
    eta = positive_liquid_parameter(value, name)
    if eta > 1
        throw(ArgumentError("$name must be at most one"))
    end
    return eta
end

function turbine_table(ratios, values, efficiency)
    if length(ratios) != length(values) || length(values) < 2
        throw(ArgumentError("each turbine map needs at least two pressure ratios and as many values"))
    end
    x = [positive_liquid_parameter(p, :pressure_ratios) for p in ratios]
    if first(x) <= 1 || !all(diff(x) .> 0)
        throw(ArgumentError("turbine map pressure ratios must increase strictly above one"))
    end
    if efficiency
        y = [turbine_efficiency(z, :efficiencies) for z in values]
    else
        y = [positive_liquid_parameter(z, :flows_kg_s) for z in values]
    end
    return x, y
end

function TurbineMap(; nominal_pressure_ratio=2, nominal_mass_flow_kg_s=48, efficiency=0.8,
        flow_ratios=(), flows_kg_s=(), efficiency_ratios=(), efficiencies=(),
        mechanical_efficiency=0.9, reference_pressure_Pa=101325, reference_temperature_K=288.15,
        reference_relative_humidity=0, variable_nozzle=false, minimum_opening=1e-3, maximum_opening=1, model=:checked)
    ratio = positive_liquid_parameter(nominal_pressure_ratio, :nominal_pressure_ratio)
    if ratio <= 1
        throw(ArgumentError("nominal_pressure_ratio must exceed one"))
    end
    mass = positive_liquid_parameter(nominal_mass_flow_kg_s, :nominal_mass_flow_kg_s)
    eta = turbine_efficiency(efficiency, :efficiency)
    if all(isempty, (flow_ratios, flows_kg_s, efficiency_ratios, efficiencies))
        px, mx, py, ey = Float64[], Float64[], Float64[], Float64[]
    else
        px, mx = turbine_table(flow_ratios, flows_kg_s, false)
        py, ey = turbine_table(efficiency_ratios, efficiencies, true)
    end
    mech = turbine_efficiency(mechanical_efficiency, :mechanical_efficiency)
    temperature = positive_liquid_parameter(reference_temperature_K, :reference_temperature_K)
    pressure = positive_liquid_parameter(reference_pressure_Pa, :reference_pressure_Pa)
    humidity = liquid_parameter(reference_relative_humidity, :reference_relative_humidity)
    variable = liquid_flag(variable_nozzle, :variable_nozzle)
    low = positive_liquid_parameter(minimum_opening, :minimum_opening)
    high = positive_liquid_parameter(maximum_opening, :maximum_opening)
    if low >= high || humidity < 0 || humidity > 1
        throw(ArgumentError("minimum_opening must be below maximum_opening and reference RH must be in [0,1]"))
    end
    checked = liquid_choice(model, :model, (:checked, :simscape_r2026a)) === :checked
    return TurbineMap(ratio, mass, eta, px, mx, py, ey, mech, temperature, pressure, humidity, variable,
        low, high, checked)
end

# 역류에서는 압력비의 역수로 만든 격자를 사용한다. 압력비 1에서 질량 유량은 0이다.
@inline function turbine_lookup(ratios, values, ratio, backward, flow)
    grid(i) = backward ? 1 / ratios[i] : ratios[i]
    before(x) = backward ? ratio > x : ratio < x
    if before(grid(1))
        if flow
            return values[1] * (ratio - 1) / (grid(1) - 1)
        end
        return values[1] + zero(ratio)
    end
    last = length(ratios)
    if !flow && !before(grid(last))
        return values[last] + zero(ratio)
    end
    i = 1
    while i < last - 1 && !before(grid(i + 1))
        i += 1
    end
    # 유량은 끝 구간의 기울기로 외삽하고 효율은 끝값을 유지한다.
    fraction = (ratio - grid(i)) / (grid(i + 1) - grid(i))
    return values[i] + fraction * (values[i + 1] - values[i])
end

@inline function turbine_performance(curve, ratio)
    if isempty(curve.flows_kg_s)
        x = 1 - 1 / ratio^2
        mass = curve.mass_flow_kg_s * x / sqrt(sqrt(x^2 + 1e-6)) / sqrt(1 - 1 / curve.pressure_ratio^2)
        return mass, curve.efficiency
    end
    backward = ratio < 1
    mass = turbine_lookup(curve.flow_ratios, curve.flows_kg_s, ratio, backward, true)
    efficiency = turbine_lookup(curve.efficiency_ratios, curve.efficiencies, ratio, backward, false)
    return backward ? -mass : mass, efficiency
end

abstract type ExpansionTurbine <: Component end
component_inputs(c::ExpansionTurbine) = c.curve.variable_nozzle ? 1 : 0
is_linear(::ExpansionTurbine) = false

@inline function turbomachine_work(c::ExpansionTurbine, view, point, pa, pb, speed, flow, factor, drop)
    curve = c.curve
    opening = curve.variable_nozzle ? clamp(input(point, view, 1), curve.minimum_opening, curve.maximum_opening) : 1.0
    corrected, eta = turbine_performance(curve, pa / pb)
    target = corrected * opening * (pa / curve.reference_pressure_Pa) / sqrt(factor)
    change = eta * drop
    power = flow * change
    # 1 rpm 폭의 양의 속도 근사. 역회전에서 뺄셈으로 유효 자릿수를 잃지 않게 한다.
    width = RPM_TO_RAD_S
    magnitude = sqrt(speed^2 + width^2)
    omega = speed >= 0 ? (magnitude + speed) / 2 : width^2 / (2 * (magnitude - speed))
    torque = -curve.mechanical_efficiency * power / omega
    return flow - target, change, power, torque
end

function component_outputs!(outputs, c::ExpansionTurbine, view, point, mode)
    if c.curve.checked
        flow = internal(point, view, 1)
        speed = across(point, view, length(port_domains(c)) - 1) - across(point, view, length(port_domains(c)))
        if flow < -1e-12 || speed < 0 || (speed == 0 && flow > 1e-12)
            throw(DomainError((flow, speed), "turbine requires forward flow and positive shaft speed under load"))
        end
    end
    return nothing
end

"""
    TurbineG(; area_A_m2=1, area_B_m2=1, nominal_pressure_ratio=2, nominal_mass_flow_kg_s=48, ...)

기체 터빈. A에서 들어오는 기체가 B까지 팽창할 때 등엔트로피 전엔탈피 차이에
효율을 곱한다. R은 회전자, C는 케이스다. 가변 노즐을 선택하면 개도 신호를 하나 받는다.
"""
struct TurbineG <: ExpansionTurbine
    curve::TurbineMap
    area_a_m2::Float64
    area_b_m2::Float64
    gas::GasProperties
end

function TurbineG(; area_A_m2=1, area_B_m2=1, kwargs...)
    area_a = positive_area_parameter(area_A_m2, :area_A_m2)
    area_b = positive_area_parameter(area_B_m2, :area_B_m2)
    return TurbineG(TurbineMap(; kwargs...), area_a, area_b, DEFAULT_GAS)
end

with_domain_parameters(c::TurbineG, ports) = TurbineG(c.curve, c.area_a_m2, c.area_b_m2, ports[1])
port_domains(::TurbineG) = (GAS_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::TurbineG) = (GAS_TWO_PORT_SUFFIXES..., "", "")
component_internals(::TurbineG) = 7
initial_internals(c::TurbineG) = push!(gas_two_port_start(c.gas), c.gas.atmospheric_temperature_K)

function limit_newton_step!(c::TurbineG, view, point, step)
    limit_gas_two_port_step!(step, c.gas, view)
    clip_newton_step!(step, view.internals[7], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

@inline function turbine_gas_total(gas, p, t, flow, area)
    velocity = flow / (area * gas_density(gas, t, p))
    return gas_enthalpy(gas, t) + velocity^2 / 2
end

evaluate!(residual, jacobian, c::TurbineG, view, point, mode) =
    evaluate_mapped_g!(residual, jacobian, c, view, point)

function evaluate_mapped_g!(residual, jacobian, c, view, point)
    add_gas_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(6), Val(7))
    values = seed_duals(gas_local_values(point, view, Val(6), Val(7)))
    pa, ta, pb, tb, rotor, casing, flow, phi_a, phi_b, total, out_a, out_b, inlet = values
    exponent = specific_gas_constant(c.gas.model) / gas_specific_heat(c.gas)
    ideal = inlet * exp(exponent * (protected_log(pb) - protected_log(pa)))
    h = turbine_gas_total(c.gas, pa, inlet, flow, c.area_a_m2)
    drop = h - turbine_gas_total(c.gas, pb, ideal, flow, c.area_b_m2)
    factor = inlet / c.curve.reference_temperature_K
    mass, change, power, torque = turbomachine_work(c, view, point, pa, pb, rotor - casing, flow, factor, drop)
    balance = phi_a + phi_b - power
    incoming = (h - change - total) / gas_specific_heat(c.gas)
    convection = gas_two_port_convection(c.gas, c.area_a_m2, c.area_b_m2,
        (pa, ta, pb, tb, flow, phi_a, phi_b, total, out_a, out_b))
    stamp_dual_rows!(residual, jacobian, view.internals, columns, (mass, balance, convection..., incoming))
    return centrifugal_shaft!(residual, jacobian, view, 5, columns, torque)
end

"""
    TurbineMA(; area_A_m2=1, area_B_m2=1, reference_relative_humidity=0, ...)

습공기 터빈. 비습도를 보존하며 응축이 없는 혼합 기체의 등엔트로피 상태를 푼다.
기준 상대습도와 입구 비습도에 따라 기체 상수와 비열비를 각각 보정한다.
"""
struct TurbineMA <: ExpansionTurbine
    curve::TurbineMap
    area_a_m2::Float64
    area_b_m2::Float64
    air::MoistAirProperties
end

function TurbineMA(; area_A_m2=1, area_B_m2=1, kwargs...)
    area_a = positive_area_parameter(area_A_m2, :area_A_m2)
    area_b = positive_area_parameter(area_B_m2, :area_B_m2)
    return TurbineMA(TurbineMap(; kwargs...), area_a, area_b, DEFAULT_MOIST_AIR)
end

with_domain_parameters(c::TurbineMA, ports) = TurbineMA(c.curve, c.area_a_m2, c.area_b_m2, ports[1])
port_domains(::TurbineMA) = (MOIST_AIR_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::TurbineMA) = (MOIST_AIR_TWO_PORT_SUFFIXES..., "", "")
component_internals(::TurbineMA) = 8
initial_internals(c::TurbineMA) = moist_air_source_start(c.air, 8)
limit_newton_step!(c::TurbineMA, view, point, step) = limit_moist_air_source_step!(step, c.air, view, 8)

@inline function turbomachine_air_scale(air, t, x)
    gas_constant = moist_air_gas_constant(air, x)
    cp = moist_air_specific_heat(air, t, x)
    return t * gas_constant * (1 - gas_constant / cp)
end

@inline function turbomachine_air_factor(air, curve, t, x)
    reference = curve.reference_temperature_K
    water = moist_air_specific_humidity(air, curve.reference_pressure_Pa, reference, :relative_humidity,
        curve.relative_humidity)
    return turbomachine_air_scale(air, t, x) / turbomachine_air_scale(air, reference, water)
end

evaluate!(residual, jacobian, c::TurbineMA, view, point, mode) =
    evaluate_mapped_ma!(residual, jacobian, c, view, point)

function evaluate_mapped_ma!(residual, jacobian, c, view, point)
    add_moist_air_source_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(8), Val(8))
    values = seed_duals(gas_local_values(point, view, Val(8), Val(8)))
    pa, ta, xa, pb, tb, xb, rotor, casing, flow, phi_a, phi_b, vapor, total, humidity, inlet, ideal = values
    factor = turbomachine_air_factor(c.air, c.curve, inlet, humidity)
    entropy = moist_air_isentropic_difference(c.air, pa, inlet, pb, ideal, humidity)
    h = moist_air_inner_total_enthalpy(c.air, pa, inlet, humidity, flow, c.area_a_m2)
    drop = h - moist_air_inner_total_enthalpy(c.air, pb, ideal, humidity, flow, c.area_b_m2)
    mass, change, power, torque = turbomachine_work(c, view, point, pa, pb, rotor - casing, flow, factor, drop)
    balance = phi_a + phi_b - power
    incoming = (h - change - total) / moist_air_enthalpy_scale(c.air)
    a = moist_air_port_convection(c.air, c.area_a_m2, pa, ta, xa, flow, phi_a, vapor, total, humidity)
    b = moist_air_port_convection(c.air, c.area_b_m2, pb, tb, xb, -flow, phi_b, -vapor, total, humidity)
    equations = (mass, balance, a..., b..., incoming, entropy)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return centrifugal_shaft!(residual, jacobian, view, 7, columns, torque)
end

"""
    Turbine2P(; area_A_m2=0.01, area_B_m2=0.01, nominal_mass_flow_kg_s=0.48,
        reference_temperature_K=373.15, ...)

2상 유체 터빈. 주어진 유체의 비엔트로피 표에서 등엔트로피 출구 상태를 구한다.
입구와 이상 출구의 비체적으로 각각 운동에너지를 계산하고 전엔탈피 강하에 효율을 적용한다.
"""
struct Turbine2P <: ExpansionTurbine
    curve::TurbineMap
    area_a_m2::Float64
    area_b_m2::Float64
    fluid::TwoPhaseFluid
end

function Turbine2P(; area_A_m2=0.01, area_B_m2=0.01, nominal_mass_flow_kg_s=0.48,
        reference_temperature_K=373.15, kwargs...)
    area_a = positive_area_parameter(area_A_m2, :area_A_m2)
    area_b = positive_area_parameter(area_B_m2, :area_B_m2)
    curve = TurbineMap(; nominal_mass_flow_kg_s, reference_temperature_K, kwargs...)
    return Turbine2P(curve, area_a, area_b, DEFAULT_TWO_PHASE_FLUID)
end

with_domain_parameters(c::Turbine2P, ports) = Turbine2P(c.curve, c.area_a_m2, c.area_b_m2, ports[1])
port_domains(::Turbine2P) = (TWO_PHASE_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::Turbine2P) = (TWO_PHASE_TWO_PORT_SUFFIXES..., "", "")
component_internals(::Turbine2P) = 6
limit_newton_step!(::Turbine2P, view, point, step) = limit_two_phase_source_step!(step, view, 6)

function initial_internals(c::Turbine2P)
    p = c.fluid.atmospheric_pressure_Pa
    vapor = two_phase_saturation_energies(c.fluid, p)[2]
    total = vapor + p * two_phase_state_volume(c.fluid, vapor, p)
    return [0.0, 0.0, 0.0, total, vapor, vapor]
end

evaluate!(residual, jacobian, c::Turbine2P, view, point, mode) =
    evaluate_mapped_2p!(residual, jacobian, c, view, point)

function evaluate_mapped_2p!(residual, jacobian, c, view, point)
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(6), Val(6))
    values = seed_duals(gas_local_values(point, view, Val(6), Val(6)))
    pa, ua, pb, ub, rotor, casing, flow, phi_a, phi_b, total, inlet, ideal = values
    fluid = c.fluid
    unorm, _, _ = two_phase_normalized_energy(fluid, inlet, pa)
    factor = two_phase_temperature(fluid, unorm, pa) / c.curve.reference_temperature_K
    entropy = (two_phase_state_entropy(fluid, ideal, pb) -
        two_phase_state_entropy(fluid, inlet, pa)) * TWO_PHASE_ENTROPY_ROW_SCALE_K
    h = two_phase_total_enthalpy(fluid, inlet, pa, flow, c.area_a_m2)
    drop = h - two_phase_total_enthalpy(fluid, ideal, pb, flow, c.area_b_m2)
    mass, change, power, torque = turbomachine_work(c, view, point, pa, pb, rotor - casing, flow, factor, drop)
    a = two_phase_port_convection(fluid, c.area_a_m2, pa, ua, flow, phi_a, total)
    b = two_phase_port_convection(fluid, c.area_b_m2, pb, ub, -flow, phi_b, total)
    equations = (mass, phi_a + phi_b - power, a, b, h - change - total, entropy)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return centrifugal_shaft!(residual, jacobian, view, 5, columns, torque)
end

const TURBINE_KEYS = (area_A=:area_A_m2, area_B=:area_B_m2, pr_nom=:nominal_pressure_ratio,
    mdot_nom=:nominal_mass_flow_kg_s, efficiency_constant=:efficiency, mechanical_efficiency=:mechanical_efficiency,
    p_reference=:reference_pressure_Pa, T_reference=:reference_temperature_K, pr_mdot_TLU=:flow_ratios,
    mdot_TLU=:flows_kg_s, pr_eta_TLU=:efficiency_ratios, eta_TLU=:efficiencies, variable_nozzle=:variable_nozzle,
    min_nozzle_opening=:minimum_opening, max_nozzle_opening=:maximum_opening, model=:model)
register_network_component!("turbine_g", TurbineG, TURBINE_KEYS; symbol_keywords=(:model,))
register_network_component!("turbine_ma", TurbineMA, merge(TURBINE_KEYS, (RH_reference=:reference_relative_humidity,));
    symbol_keywords=(:model,))
register_network_component!("turbine_2p", Turbine2P, TURBINE_KEYS; symbol_keywords=(:model,))
