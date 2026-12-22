# 507b 열교환기의 기체·열액체 단일 유로. 압력 손실과 열전달 상관식을 독립적으로 선택한다.
struct ChannelCurve
    axis::Vector{Float64}
    values::Vector{Float64}
end

function channel_curve(grid, values, name)
    axis = transfer_grid(grid, name)
    data = [positive_liquid_parameter(value, name) for value in values]
    if length(axis) != length(data)
        throw(ArgumentError("inconsistent $name table lengths"))
    end
    return ChannelCurve(axis, data)
end

struct FilmChannel
    loss::Symbol
    loss_coefficient::Float64
    diameter_m::Float64
    path_m::Float64
    roughness_m::Float64
    shape::Float64
    laminar::Float64
    turbulent::Float64
    loss_curve::Union{Nothing,ChannelCurve}
    film::Symbol
    coefficient_W_m2K::Float64
    heat_diameter_m::Float64
    laminar_nusselt::Float64
    colburn::Union{Nothing,ChannelCurve}
    nusselt::Union{Nothing,TransferSurface}
end

function FilmChannel(area; pressure_loss=:loss_coefficient, loss_coefficient=0.1,
        hydraulic_diameter_m=0.1, length_m=1, added_length_m=0.1, roughness_m=15e-6,
        shape_factor=64, laminar_reynolds=2000, turbulent_reynolds=4000,
        friction_reynolds=(400,1000,1500,3000,4000,6000,10000,20000,40000,60000,100000,100000000),
        friction_factors=(0.264,0.112,0.071,0.0417,0.0387,0.0268,0.025,0.0232,0.0226,0.022,0.0214,0.0214),
        euler_reynolds=(50,500,1000,2000), euler_numbers=(4.4505,0.6864,0.4791,0.3755),
        heat_transfer=:constant, coefficient_W_m2K=100, heat_area_m2=0.4, heat_length_m=1,
        laminar_nusselt=3.66, colburn_reynolds=(100,150,1000), colburn_factors=(0.019,0.013,0.002),
        nusselt_reynolds=(100,150,1000), prandtl_numbers=(1,10),
        nusselt_numbers=[3.72 4.21; 3.75 4.44; 4.21 7.15])
    loss = liquid_choice(pressure_loss, :pressure_loss, (:loss_coefficient, :haaland, :tabulated_darcy, :tabulated_euler))
    film = liquid_choice(heat_transfer, :heat_transfer, (:constant, :gnielinski, :tabulated_colburn, :tabulated_nusselt))
    coefficient = positive_liquid_parameter(loss_coefficient, :loss_coefficient)
    diameter = positive_liquid_parameter(hydraulic_diameter_m, :hydraulic_diameter_m)
    added = nonnegative_valve_parameter(added_length_m, :added_length_m)
    path = positive_liquid_parameter(length_m, :length_m) + (loss === :haaland ? added : 0.0)
    roughness = nonnegative_valve_parameter(roughness_m, :roughness_m)
    shape = positive_liquid_parameter(shape_factor, :shape_factor)
    laminar = positive_liquid_parameter(laminar_reynolds, :laminar_reynolds)
    turbulent = positive_liquid_parameter(turbulent_reynolds, :turbulent_reynolds)
    if turbulent <= laminar || film === :gnielinski && laminar <= 1000 || roughness >= diameter
        throw(ArgumentError("check relative roughness and transition Reynolds numbers for channel model"))
    end
    curve = nothing
    if loss === :tabulated_darcy
        curve = channel_curve(friction_reynolds, friction_factors, :friction_factors)
    elseif loss === :tabulated_euler
        curve = channel_curve(euler_reynolds, euler_numbers, :euler_numbers)
    end
    heat = positive_liquid_parameter(coefficient_W_m2K, :coefficient_W_m2K)
    surface = positive_area_parameter(heat_area_m2, :heat_area_m2)
    heat_diameter = 4 * area * positive_liquid_parameter(heat_length_m, :heat_length_m) / surface
    nusselt = positive_liquid_parameter(laminar_nusselt, :laminar_nusselt)
    colburn = nothing
    table = nothing
    if film === :tabulated_colburn
        colburn = channel_curve(colburn_reynolds, colburn_factors, :colburn_factors)
    elseif film === :tabulated_nusselt
        table = transfer_surface(nusselt_reynolds, prandtl_numbers, nusselt_numbers, :nusselt_numbers)
    end
    return FilmChannel(loss, coefficient, diameter, path, roughness, shape, laminar, turbulent, curve,
        film, heat, heat_diameter, nusselt, colburn, table)
end

struct DissipationChannel
    curve::ChannelCurve
    reference_temperature_K::Float64
    reference_pressure_Pa::Float64
end

function DissipationChannel(area; flow_kg_s=(0.3,0.5,1,1.5,2,2.5),
        drop_Pa=(3000,5000,10000,25000,35000,50000), reference_temperature_K=293.15,
        reference_pressure_Pa=101325)
    flow = transfer_grid(flow_kg_s, :flow_kg_s)
    drop = transfer_grid(drop_Pa, :drop_Pa)
    if length(flow) != length(drop) || (first(flow) == 0) != (first(drop) == 0)
        throw(ArgumentError("supply equal length, increasing flow and pressure drop data with a common origin"))
    end
    if first(flow) > 0
        pushfirst!(flow, 0.0)
        pushfirst!(drop, 0.0)
    end
    temperature = positive_thermal_parameter(reference_temperature_K, :reference_temperature_K)
    pressure = positive_liquid_parameter(reference_pressure_Pa, :reference_pressure_Pa)
    return DissipationChannel(ChannelCurve(flow, drop), temperature, pressure)
end

struct ExchangerChannel{F,L} <: Component
    area_m2::Float64
    volume_m3::Float64
    dynamic::Bool
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    nominal_pressure_Pa::Float64
    nominal_temperature_K::Float64
    threshold_kg_s::Float64
    law::L
    fluid::F
end

"""
    HeatExchangerInterfaceG(; area_m2=0.01, volume_m3=0.01, dynamic_compressibility=true, ...)

기체 유로. A와 B에서 유입되는 질량 유량 [kg/s]의 차를 반으로 나눠 평균 유량 ṁ을 구한다.
열 포트 H의 온도는 입구 온도이며 출력은 C = ṁ cₚ [W/K]와 열전달계수 [W/(m² K)]다.
"""
const HeatExchangerInterfaceG = ExchangerChannel{GasProperties,FilmChannel}

"""
    HeatExchangerInterfaceTL(; area_m2=0.01, volume_m3=0.01, dynamic_compressibility=true, ...)

열액체 유로. 출력은 C = ṁ cₚ [W/K]와 유체·벽 열전달계수 [W/(m² K)]다.
비열은 내부 압력에서 입구와 내부 온도로 각각 구한 뒤 평균한다.
"""
const HeatExchangerInterfaceTL = ExchangerChannel{ThermalLiquidFluid,FilmChannel}

"""
    SpecificDissipationHeatExchangerInterfaceG(; flow_kg_s, drop_Pa, ...)

기체 유로의 압력차 표를 밀도비 ρ_ref / ρ_in으로 보정한다.
출력은 비열 [J/(kg K)]과 부호 있는 평균 질량 유량 [kg/s]이다.
"""
const SpecificDissipationHeatExchangerInterfaceG = ExchangerChannel{GasProperties,DissipationChannel}

"""
    SpecificDissipationHeatExchangerInterfaceTL(; flow_kg_s, drop_Pa, ...)

열액체 유로의 압력차 표를 밀도비 ρ_ref / ρ_in으로 보정한다.
출력은 평균 비열 [J/(kg K)]과 평균 질량 유량 [kg/s]이다.
"""
const SpecificDissipationHeatExchangerInterfaceTL = ExchangerChannel{ThermalLiquidFluid,DissipationChannel}

function ExchangerChannel{F,L}(; area_m2=0.01, volume_m3=0.01, dynamic_compressibility=true,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, nominal_pressure_Pa=101325,
        nominal_temperature_K=293.15, threshold_kg_s=nothing, kwargs...) where {F,L}
    area = positive_area_parameter(area_m2, :area_m2)
    volume = positive_liquid_parameter(volume_m3, :volume_m3)
    if !isa(dynamic_compressibility, Bool)
        throw(ArgumentError("dynamic_compressibility must be boolean"))
    end
    pressure = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    temperature = positive_thermal_parameter(initial_temperature_K, :initial_temperature_K)
    nominal_p = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    nominal_t = positive_thermal_parameter(nominal_temperature_K, :nominal_temperature_K)
    default = F === GasProperties ? (L === FilmChannel ? 1e-4 : 1e-6) : 1e-3
    threshold = isnothing(threshold_kg_s) ? default : positive_liquid_parameter(threshold_kg_s, :threshold_kg_s)
    fluid = F === GasProperties ? DEFAULT_GAS : DEFAULT_THERMAL_LIQUID
    return ExchangerChannel{F,L}(area, volume, dynamic_compressibility, pressure, temperature,
        nominal_p, nominal_t, threshold, L(area; kwargs...), fluid)
end

function with_domain_parameters(c::ExchangerChannel, ports)
    return typeof(c)(c.area_m2, c.volume_m3, c.dynamic, c.initial_pressure_Pa, c.initial_temperature_K,
        c.nominal_pressure_Pa, c.nominal_temperature_K, c.threshold_kg_s, c.law, ports[1])
end

port_domains(::ExchangerChannel{GasProperties}) = (GAS_TWO_PORTS..., Thermal)
port_domains(::ExchangerChannel{ThermalLiquidFluid}) = (TL_TWO_PORTS..., Thermal)
port_node_suffixes(::ExchangerChannel{GasProperties}) = (GAS_TWO_PORT_SUFFIXES..., "")
port_node_suffixes(::ExchangerChannel{ThermalLiquidFluid}) = (TL_TWO_PORT_SUFFIXES..., "")
component_states(c::ExchangerChannel) = c.dynamic || c.fluid isa ThermalLiquidFluid ? 2 : 1
component_outputs(::ExchangerChannel) = 2
component_internals(::ExchangerChannel{GasProperties}) = 7
component_internals(::ExchangerChannel{ThermalLiquidFluid}) = 8
has_state_dependent_coefficients(::ExchangerChannel) = true
is_linear(::ExchangerChannel) = false

function initial_states(c::ExchangerChannel)
    if c.dynamic
        return [c.initial_pressure_Pa, c.initial_temperature_K]
    elseif c.fluid isa ThermalLiquidFluid
        # 정적 압력 모드에서 첫 상태는 정적비열을 구할 때 쓰는 등적 압력 변화량이다.
        return [0.0, c.initial_temperature_K]
    end
    return [c.initial_temperature_K]
end

function initial_internals(c::ExchangerChannel)
    temperature = c.initial_temperature_K
    # ṁ_A, ṁ_B, Φ_A, Φ_B, T_outA, T_outB, Q_H. 열액체는 마지막에 u_I가 더 있다.
    values = [0.0, 0.0, 0.0, 0.0, temperature, temperature, 0.0]
    if c.fluid isa ThermalLiquidFluid
        push!(values, tl_internal_energy(c.fluid, temperature, c.initial_pressure_Pa).value)
    end
    return values
end

function limit_newton_step!(c::ExchangerChannel, view, point, step)
    clip_port_temperature_steps!(step, view, 2)
    for i in (5, 6)
        clip_newton_step!(step, view.internals[i], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    if c.fluid isa ThermalLiquidFluid
        clip_newton_step!(step, view.internals[8], thermal_liquid_energy_step_limit(c.fluid))
    end
    return nothing
end

@inline channel_density(gas::GasProperties, temperature, pressure) = gas_density(gas, temperature, pressure)
@inline channel_density(fluid::ThermalLiquidFluid, temperature, pressure) = tl_density(fluid, temperature, pressure).value
@inline channel_viscosity(gas::GasProperties, temperature, pressure) = gas_dynamic_viscosity(gas)
@inline channel_viscosity(fluid::ThermalLiquidFluid, temperature, pressure) = tl_dynamic_viscosity(fluid, temperature, pressure).value

@inline function channel_density(fluid::ThermalLiquidFluid, temperature::LocalDual, pressure::LocalDual)
    return tl_valid_property_dual(tl_density, fluid, pressure, temperature)
end

@inline function channel_viscosity(fluid::ThermalLiquidFluid, temperature::LocalDual, pressure::LocalDual)
    return tl_valid_property_dual(tl_dynamic_viscosity, fluid, pressure, temperature)
end

@inline function channel_friction(reynolds, relative_roughness)
    argument = 6.9 / reynolds + (relative_roughness / 3.7)^1.11
    return 1 / ((-1.8 / log(10)) * log(argument))^2
end

# 한쪽 반 체적의 압력 강하 [Pa]. 점성 손실의 층류 극한은 유량에 비례한다.
@inline function channel_drop(law::FilmChannel, mass, area, density, viscosity)
    reynolds = abs(mass) * law.diameter_m / (area * viscosity)
    scale = mass * viscosity / (4 * density * law.diameter_m * area)
    curve = law.loss_curve
    if law.loss === :loss_coefficient
        low = law.loss_coefficient * law.laminar
        high = law.loss_coefficient * reynolds
    elseif law.loss === :tabulated_euler
        low = fitting_table_lookup(curve.axis, curve.values, law.laminar) * law.laminar
        high = fitting_table_lookup(curve.axis, curve.values, reynolds) * reynolds
    else
        ratio = law.path_m / law.diameter_m
        low = law.shape * ratio
        if reynolds <= law.laminar
            return low * scale
        end
        friction = law.loss === :haaland ? channel_friction(reynolds, law.roughness_m / law.diameter_m) :
            fitting_table_lookup(curve.axis, curve.values, reynolds)
        high = friction * ratio * reynolds
    end
    return scale * smooth_blend(low, high, law.laminar, law.turbulent, reynolds)
end

# 표의 원점에서부터 선형 연결한다. 두 반쪽은 공통 입구 밀도로 보정한다.
@inline function channel_drop(law::DissipationChannel, mass, correction)
    curve = law.curve
    size = abs(mass)
    if size <= curve.axis[2]
        drop = mass * (curve.values[2] / curve.axis[2])
    else
        drop = fitting_table_lookup(curve.axis, curve.values, size)
        if mass < 0
            drop = -drop
        end
    end
    return 0.5 * correction * drop
end

@inline channel_weight(c, mass) = (1 + tanh(3 * mass / c.threshold_kg_s)) / 2

function channel_momentum!(residual, jacobian, c, view, point)
    rows = view.internals
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4), rows[1], rows[2])
    values = (across(point, view, 1), across(point, view, 2), across(point, view, 3), across(point, view, 4),
        internal(point, view, 1), internal(point, view, 2))
    pa, ta, pb, tb, ma, mb = seed_duals(values)
    pressure = c.dynamic ? zero(pa) + state(point, view, 1) : (pa + pb) / 2
    temperature = zero(pa) + state(point, view, component_states(c))
    weight = channel_weight(c, (ma - mb) / 2)
    law = c.law
    if law isa FilmChannel
        density = channel_density(c.fluid, temperature, pressure)
        viscosity = channel_viscosity(c.fluid, temperature, pressure)
        drop_a = channel_drop(law, ma, c.area_m2, density, viscosity)
        drop_b = channel_drop(law, mb, c.area_m2, density, viscosity)
    else
        reference = channel_density(c.fluid, law.reference_temperature_K, law.reference_pressure_Pa)
        inlet = weight * channel_density(c.fluid, ta, pa) + (1 - weight) * channel_density(c.fluid, tb, pb)
        drop_a = channel_drop(law, ma, reference / inlet)
        drop_b = channel_drop(law, mb, reference / inlet)
    end
    if c.dynamic
        first = pa - pressure - drop_a
        second = pb - pressure - drop_b
    else
        first = pa - pb - drop_a + drop_b
        second = ma + mb
    end
    # H는 유로 입구 온도를 나타낸다. 유량이 0이면 A와 B의 평균이 된다.
    inlet_temperature = weight * ta + (1 - weight) * tb
    stamp_dual_rows!(residual, jacobian, (rows[1], rows[2], rows[7]), columns, (first, second, -inlet_temperature))
    residual[rows[7]] += across(point, view, 5)
    add_jacobian!(jacobian, rows[7], port_node(view, 5), 1.0)
    for (port, index) in ((1,1), (2,3), (3,2), (4,4), (5,7))
        add_flow!(residual, view, port, internal(point, view, index))
        add_jacobian!(jacobian, port_node(view, port), rows[index], 1.0)
    end
    return pressure.value, temperature.value
end

function evaluate!(residual, jacobian, c::ExchangerChannel{GasProperties}, view, point, mode)
    pressure, temperature = channel_momentum!(residual, jacobian, c, view, point)
    gas = c.fluid
    rows = view.internals
    for i in 1:2
        port = 2 * i - 1
        columns = (port_node(view, 1), port_node(view, 3), port_node(view, port+1), rows[i], rows[i+2], rows[i+4])
        values = (across(point, view, 1), across(point, view, 3), across(point, view, port+1),
            internal(point, view, i), internal(point, view, i+2), internal(point, view, i+4))
        pa, pb, node_temperature, mass, energy, outlet = seed_duals(values)
        inner_pressure = c.dynamic ? pressure : (pa + pb) / 2
        density = gas_density(gas, temperature, inner_pressure)
        enthalpy = gas_enthalpy(gas, temperature) + (mass / (c.area_m2 * density))^2 / 2
        equations = gas_port_convection(gas, c.area_m2, i == 1 ? pa : pb, node_temperature,
            mass, energy, outlet, enthalpy)
        stamp_dual_rows!(residual, jacobian, (rows[i+2], rows[i+4]), columns, equations)
    end
    return nothing
end

@inline channel_port_conductance(c::ExchangerChannel, i) = port_conductance(c.fluid, c.area_m2)

function evaluate!(residual, jacobian, c::ExchangerChannel{ThermalLiquidFluid}, view, point, mode)
    pressure, temperature = channel_momentum!(residual, jacobian, c, view, point)
    rows = view.internals
    inner = internal(point, view, 8)
    for i in 1:2
        conductance = channel_port_conductance(c, i)
        columns = ConvectionColumns(rows[i], rows[i+2], rows[i+4], rows[8])
        evaluate_port_convection!(residual, jacobian, c.fluid, conductance, view, point, columns, 1.0,
            internal(point, view, i), internal(point, view, i+2), internal(point, view, i+4), inner,
            rows[i+2], rows[i+4], 2*i-1, 2*i)
    end
    energy = tl_internal_energy(c.fluid, temperature, pressure)
    residual[rows[8]] += inner - energy.value
    add_jacobian!(jacobian, rows[8], rows[8], 1.0)
    if !c.dynamic
        for port in (1, 3)
            add_jacobian!(jacobian, rows[8], port_node(view, port), -energy.slope_p / 2)
        end
    end
    return nothing
end

@inline function channel_volume_heat(gas::GasProperties, temperature, pressure)
    return gas.model.specific_heat_volume_J_kgK
end

@inline function channel_volume_heat(fluid::ThermalLiquidFluid, temperature, pressure)
    density = tl_density(fluid, temperature, pressure).value
    expansion = tl_expansion(fluid, temperature, pressure).value
    modulus = tl_bulk_modulus(fluid, temperature, pressure).value
    cp = tl_specific_heat(fluid, temperature, pressure).value
    return cp - temperature * expansion^2 * modulus / density
end

function state_derivatives!(dx, c::ExchangerChannel, view, point, mode)
    net_heat = internal(point, view, 3) + internal(point, view, 4) + internal(point, view, 7)
    if c.dynamic
        pressure = state(point, view, 1)
        temperature = state(point, view, 2)
        mass = internal(point, view, 1) + internal(point, view, 2)
        rates = c.fluid isa GasProperties ? gas_chamber_rates : chamber_rates
        dp, dt = rates(c.fluid, c.volume_m3, pressure, temperature, mass, net_heat)
        dx[view.states[1]] = dp
        dx[view.states[2]] = dt
    else
        # 압축성을 끄면 질량은 공칭 상태에서 고정되고 dU/dt = m₀ cᵥ dT/dt다.
        pressure = (across(point, view, 1) + across(point, view, 3)) / 2
        density = channel_density(c.fluid, c.nominal_temperature_K, c.nominal_pressure_Pa)
        temperature = state(point, view, component_states(c))
        effective = c.fluid isa ThermalLiquidFluid ? pressure + state(point, view, 1) : pressure
        cv = channel_volume_heat(c.fluid, temperature, effective)
        if !isfinite(cv) || cv <= 0
            throw(DomainError(cv, "nonpositive constant-volume heat capacity"))
        end
        rate = net_heat / (density * c.volume_m3 * cv)
        dx[view.states[component_states(c)]] = rate
        if c.fluid isa ThermalLiquidFluid
            # 등적 과정에서 dρ = 0이므로 dp = α β dT를 함께 적분한다.
            expansion = tl_expansion(c.fluid, temperature, effective).value
            modulus = tl_bulk_modulus(c.fluid, temperature, effective).value
            dx[view.states[1]] = expansion * modulus * rate
        end
    end
    return nothing
end

@inline function channel_average(lookup, fluid, temperature, pressure, ta, tb, weight)
    inside = lookup(fluid, temperature, pressure).value
    inlet = weight * lookup(fluid, ta, pressure).value + (1 - weight) * lookup(fluid, tb, pressure).value
    return (inside + inlet) / 2
end

@inline function channel_transport(gas::GasProperties, temperature, pressure, ta, tb, weight)
    cp = gas_specific_heat(gas)
    viscosity = gas_dynamic_viscosity(gas)
    conductivity = gas_conductivity(gas)
    return cp, viscosity, conductivity, cp * viscosity / conductivity
end

@inline function channel_transport(fluid::ThermalLiquidFluid, temperature, pressure, ta, tb, weight)
    cp = channel_average(tl_specific_heat, fluid, temperature, pressure, ta, tb, weight)
    viscosity = channel_average(tl_dynamic_viscosity, fluid, temperature, pressure, ta, tb, weight)
    conductivity = channel_average(tl_conductivity, fluid, temperature, pressure, ta, tb, weight)
    prandtl = channel_average(tl_prandtl, fluid, temperature, pressure, ta, tb, weight)
    return cp, viscosity, conductivity, prandtl
end

function channel_film(law, mass_flux, viscosity, conductivity, prandtl)
    if law.film === :constant
        return law.coefficient_W_m2K
    end
    diameter = law.heat_diameter_m
    reynolds = abs(mass_flux) * diameter / viscosity
    if law.film === :gnielinski
        # 관내 상관식은 압력 경로의 Re를, 열전달 표는 열 경로의 Re를 쓴다.
        reynolds = abs(mass_flux) * law.diameter_m / viscosity
        nusselt = law.laminar_nusselt
        if reynolds > law.laminar
            roughness = law.loss === :haaland ? law.roughness_m / law.diameter_m : 1e-4
            friction = channel_friction(reynolds, roughness) / 8
            turbulent = friction * (reynolds - 1000) * prandtl /
                (1 + 12.7 * sqrt(friction) * (prandtl^(2/3) - 1))
            nusselt = smooth_blend(nusselt, turbulent, law.laminar, law.turbulent, reynolds)
        end
    elseif law.film === :tabulated_colburn
        curve = law.colburn
        factor = fitting_table_lookup(curve.axis, curve.values, reynolds)
        nusselt = factor * reynolds * cbrt(prandtl)
    else
        nusselt = transfer_lookup(law.nusselt, reynolds, prandtl)
    end
    return nusselt * conductivity / diameter
end

function component_outputs!(outputs, c::ExchangerChannel, view, point, mode)
    pressure = c.dynamic ? state(point, view, 1) : (across(point, view, 1) + across(point, view, 3)) / 2
    temperature = state(point, view, component_states(c))
    fluid = c.fluid
    if !isfinite(temperature) || temperature < fluid.minimum_temperature_K || temperature > fluid.maximum_temperature_K
        throw(DomainError(temperature, "channel temperature outside fluid range"))
    end
    if !isfinite(pressure) || pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
        throw(DomainError(pressure, "channel pressure outside fluid range"))
    end
    mass = (internal(point, view, 1) - internal(point, view, 2)) / 2
    cp, viscosity, conductivity, prandtl = channel_transport(fluid, temperature, pressure,
        across(point, view, 2), across(point, view, 4), channel_weight(c, mass))
    if c.law isa FilmChannel
        outputs[view.outputs[1]] = mass * cp
        outputs[view.outputs[2]] = channel_film(c.law, mass / c.area_m2, viscosity, conductivity, prandtl)
    else
        outputs[view.outputs[1]] = cp
        outputs[view.outputs[2]] = mass
    end
    return nothing
end

const GAS_CHANNEL_KEYS = (gas_volume=:volume_m3, dynamic_compressibility=:dynamic_compressibility,
    p_init=:initial_pressure_Pa, T_init=:initial_temperature_K, p_nominal=:nominal_pressure_Pa,
    T_nominal=:nominal_temperature_K)
const TL_CHANNEL_KEYS = (liquid_volume=:volume_m3, dynamic_compressibility=:dynamic_compressibility,
    p0=:initial_pressure_Pa, T0=:initial_temperature_K, p_nominal=:nominal_pressure_Pa,
    T_nominal=:nominal_temperature_K)
const FILM_CHANNEL_KEYS = (min_flow_area=:area_m2, Dh_press=:hydraulic_diameter_m, Re_lam=:laminar_reynolds,
    Re_tur=:turbulent_reynolds, pressure_loss_spec=:pressure_loss, pressure_loss_coeff=:loss_coefficient,
    length_press=:length_m, length_add=:added_length_m, roughness=:roughness_m, shape_factor=:shape_factor,
    Re_friction_TLU=:friction_reynolds, friction_factor_TLU=:friction_factors,
    Re_Euler_TLU=:euler_reynolds, Euler_TLU=:euler_numbers, heat_transfer_spec=:heat_transfer,
    heat_coeff=:coefficient_W_m2K, heat_transfer_area=:heat_area_m2, length_heat=:heat_length_m,
    Nu_lam=:laminar_nusselt, Re_Colburn_TLU=:colburn_reynolds, Colburn_factor_TLU=:colburn_factors,
    Re_Nu_TLU=:nusselt_reynolds, Pr_Nu_TLU=:prandtl_numbers, Nu_TLU=:nusselt_numbers)
const DISSIPATION_CHANNEL_KEYS = (area=:area_m2, mdot_dp_TLU=:flow_kg_s, p_diff_TLU=:drop_Pa,
    T_ref_in=:reference_temperature_K, p_ref_in=:reference_pressure_Pa, mdot_threshold=:threshold_kg_s)
register_network_component!("heat_exchanger_interface_g", HeatExchangerInterfaceG,
    (; GAS_CHANNEL_KEYS..., FILM_CHANNEL_KEYS..., mdot_threshold=:threshold_kg_s);
    symbol_keywords=(:pressure_loss,:heat_transfer))
register_network_component!("heat_exchanger_interface_tl", HeatExchangerInterfaceTL,
    (; TL_CHANNEL_KEYS..., FILM_CHANNEL_KEYS...); symbol_keywords=(:pressure_loss,:heat_transfer))
register_network_component!("specific_dissipation_heat_exchanger_interface_g", SpecificDissipationHeatExchangerInterfaceG,
    (; GAS_CHANNEL_KEYS..., DISSIPATION_CHANNEL_KEYS...))
register_network_component!("specific_dissipation_heat_exchanger_interface_tl", SpecificDissipationHeatExchangerInterfaceTL,
    (; TL_CHANNEL_KEYS..., DISSIPATION_CHANNEL_KEYS...))
