# 504b 열액체 축압기. 기체 압축과 끝 접촉이 체적에 대한 액체 압력의 기울기를 정한다.
"""
    GasChargedAccumulatorTL(; total_volume_m3=8e-3, dead_volume_m3=4e-5, precharge_gauge_Pa=0,
        polytropic_index=1.4, area_m2=0.01, stiffness_Pa_m3=1e10, damping_Pa_s_m6=1e10,
        initial_volume_m3=5e-3, initial_temperature_K=293.15)

열액체 A와 열 포트 H를 갖는다. 액체가 남아 있는 구간을 푼다. 기체 압력은 (p_atm + p₀)(Vₜ/(Vₜ − V))ⁿ [Pa]이다.
접촉 중 눌리는 방향에서는 강성 K에 D |ṁ_A|/ρ를 더한다.
질량식 dm/dt = ṁ_A와 에너지식 m cₚ Ṫ − V T α ṗ = Φ_A + Q_H − h ṁ_A를 함께 푼다.
"""
struct GasChargedAccumulatorTL <: Component
    load::AccumulatorGasIL
    capacity_m3::Float64
    precharge_gauge_Pa::Float64
    area_m2::Float64
    stiffness_Pa_m3::Float64
    damping_Pa_s_m6::Float64
    initial_volume_m3::Float64
    initial_temperature_K::Float64
    chamber::ConstantVolumeChamberTL
end

function GasChargedAccumulatorTL(; total_volume_m3=8e-3, dead_volume_m3=4e-5, precharge_gauge_Pa=0,
        polytropic_index=1.4, area_m2=0.01, stiffness_Pa_m3=1e10, damping_Pa_s_m6=1e10,
        initial_volume_m3=5e-3, initial_temperature_K=293.15)
    total = positive_liquid_parameter(total_volume_m3, :total_volume_m3)
    dead = positive_liquid_parameter(dead_volume_m3, :dead_volume_m3)
    if dead >= total || total - dead >= total
        throw(ArgumentError("the minimum gas volume must leave a positive liquid capacity"))
    end
    start = positive_liquid_parameter(initial_volume_m3, :initial_volume_m3)
    if start > total - dead
        throw(ArgumentError("the initial liquid volume exceeds the available capacity"))
    end
    gauge = liquid_parameter(precharge_gauge_Pa, :precharge_gauge_Pa)
    damping = liquid_parameter(damping_Pa_s_m6, :damping_Pa_s_m6)
    if gauge < 0 || damping < 0
        throw(ArgumentError("precharge gauge pressure and damping must be nonnegative"))
    end
    gas = AccumulatorGasIL(total, positive_liquid_parameter(polytropic_index, :polytropic_index))
    area = positive_area_parameter(area_m2, :area_m2)
    stop = positive_liquid_parameter(stiffness_Pa_m3, :stiffness_Pa_m3)
    temperature = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    fluid = DEFAULT_THERMAL_LIQUID
    pressure, _ = accumulator_load(gas, fluid.atmospheric_pressure_Pa + gauge, start)
    chamber = ConstantVolumeChamberTL(start, [area], pressure, temperature, fluid)
    return GasChargedAccumulatorTL(gas, total - dead, gauge, area, stop, damping, start, temperature,
        chamber)
end

function with_domain_parameters(component::GasChargedAccumulatorTL, parameters)
    fluid = parameters[1]
    temperature = component.initial_temperature_K
    if temperature < fluid.minimum_temperature_K || temperature > fluid.maximum_temperature_K
        throw(ArgumentError("accumulator initial temperature outside liquid tables"))
    end
    preload = fluid.atmospheric_pressure_Pa + component.precharge_gauge_Pa
    pressure, _ = accumulator_load(component.load, preload, component.initial_volume_m3)
    if pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
        throw(ArgumentError("accumulator initial pressure outside liquid tables"))
    end
    chamber = ConstantVolumeChamberTL(component.initial_volume_m3, [component.area_m2], pressure, temperature, fluid)
    return GasChargedAccumulatorTL(component.load, component.capacity_m3, component.precharge_gauge_Pa,
        component.area_m2, component.stiffness_Pa_m3, component.damping_Pa_s_m6, component.initial_volume_m3,
        temperature, chamber)
end

# 포트 열수송과 열 절점 조립은 한 포트 체적실과 같다. 저장식만 움직이는 경계에 맞게 푼다.
port_domains(component::GasChargedAccumulatorTL) = port_domains(component.chamber)
port_node_suffixes(component::GasChargedAccumulatorTL) = port_node_suffixes(component.chamber)
component_states(::GasChargedAccumulatorTL) = 2
component_internals(::GasChargedAccumulatorTL) = 4
is_linear(::GasChargedAccumulatorTL) = false
has_state_dependent_coefficients(::GasChargedAccumulatorTL) = true
initial_states(component::GasChargedAccumulatorTL) = initial_states(component.chamber)
initial_internals(component::GasChargedAccumulatorTL) = initial_internals(component.chamber)

function limit_newton_step!(component::GasChargedAccumulatorTL, view, point, step)
    return limit_newton_step!(component.chamber, view, point, step)
end

@inline function evaluate!(residual, jacobian, component::GasChargedAccumulatorTL, view, point, mode)
    return evaluate!(residual, jacobian, component.chamber, view, point, mode)
end

# 상태는 압력과 온도다. 접촉 중의 감쇠는 국소 압력 기울기에 들어간다.
# 체적을 직접 적분해 매번 감쇠력을 대수적으로 더하면 유량 반전에서 저장 압력이 달라진다.
function accumulator_volume_tl(component, pressure, flow, density)
    fluid = component.chamber.fluid
    preload = fluid.atmospheric_pressure_Pa + component.precharge_gauge_Pa
    if !isfinite(pressure) || pressure <= preload
        throw(DomainError(pressure, "thermal accumulator requires a positive liquid volume"))
    end
    gas = component.load
    capacity = component.capacity_m3
    free = -gas.total_m3 * expm1(log(preload / pressure) / gas.exponent)
    if free < capacity
        return free, gas.exponent * pressure / (gas.total_m3 - free)
    end
    stop = component.stiffness_Pa_m3 + component.damping_Pa_s_m6 * max(flow, 0.0) / density
    volume = capacity
    for iteration in 1:48
        support, slope = accumulator_load(gas, preload, volume)
        residual = support + (volume - capacity) * stop - pressure
        tangent = slope + stop
        if abs(residual) <= 8 * (eps(pressure) + tangent * eps(volume))
            return volume, tangent
        end
        trial = volume - residual / tangent
        volume = trial < gas.total_m3 ? trial : (volume + gas.total_m3) / 2
    end
    throw(NuriCore.ConvergenceError("열액체 축압기의 접촉 체적을 구하지 못했습니다."))
end

function state_derivatives!(dx, component::GasChargedAccumulatorTL, view, point, mode)
    fluid = component.chamber.fluid
    pressure = state(point, view, 1)
    temperature = state(point, view, 2)
    flow = internal(point, view, 1)
    power = internal(point, view, 2) + internal(point, view, 4)
    density = tl_density(fluid, temperature, pressure).value
    enthalpy = tl_internal_energy(fluid, temperature, pressure).value + pressure / density
    bulk = tl_bulk_modulus(fluid, temperature, pressure).value
    expansion = tl_expansion(fluid, temperature, pressure).value
    heat_capacity = tl_specific_heat(fluid, temperature, pressure).value
    volume, stiffness = accumulator_volume_tl(component, pressure, flow, density)
    # 두 보존식에 V̇ = ṗ/K를 대입하고 Ṫ를 소거한다.
    mass = density * volume
    thermal_rate = (power - flow * enthalpy) / (mass * heat_capacity)
    coupling = temperature * expansion / (density * heat_capacity)
    storage = density / stiffness + mass * (1 / bulk - expansion * coupling)
    if !isfinite(storage) || storage <= 0
        throw(DomainError(storage, "nonpositive accumulator pressure capacity"))
    end
    pressure_rate = (flow + mass * expansion * thermal_rate) / storage
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = thermal_rate + coupling * pressure_rate
    return nothing
end

function component_outputs!(outputs, component::GasChargedAccumulatorTL, view, point, mode)
    fluid = component.chamber.fluid
    pressure = state(point, view, 1)
    temperature = state(point, view, 2)
    preload = fluid.atmospheric_pressure_Pa + component.precharge_gauge_Pa
    if !isfinite(pressure) || pressure <= preload || pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
        throw(DomainError(pressure, "no liquid remaining or pressure outside the accumulator range"))
    end
    if !isfinite(temperature) || temperature < fluid.minimum_temperature_K || temperature > fluid.maximum_temperature_K
        throw(DomainError(temperature, "accumulator temperature outside liquid tables"))
    end
    return nothing
end

register_network_component!("gas_charged_accumulator_tl", GasChargedAccumulatorTL,
    (capacity=:total_volume_m3, dead_volume=:dead_volume_m3, p_precharge_gauge=:precharge_gauge_Pa,
        k_sh=:polytropic_index, area=:area_m2, stiff_coeff=:stiffness_Pa_m3, damping_coeff=:damping_Pa_s_m6,
        liquid_volume=:initial_volume_m3, T_I=:initial_temperature_K))
