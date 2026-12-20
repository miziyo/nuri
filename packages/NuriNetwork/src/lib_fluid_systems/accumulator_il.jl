# 504a 등온 액체 축압기. 액체 질량을 상태로 적분하고 압력을 체적과 물성에서 구한다.
struct AccumulatorGasIL
    total_m3::Float64
    exponent::Float64
end

struct AccumulatorSpringIL
    slope_Pa_m3::Float64
end

struct AccumulatorIL{Load} <: Component
    load::Load
    capacity_m3::Float64
    preload_Pa::Float64
    stiffness_Pa_m3::Float64
    compressible::Bool
    initial_volume_m3::Float64
    fluid::IsothermalLiquidFluid
end

"""
    GasChargedAccumulatorIL(; total_volume_m3=8e-3, dead_volume_m3=4e-5, precharge_pressure_Pa=1e6,
        polytropic_index=1.4, stiffness_Pa_m3=1e10, dynamic_compressibility=true, initial_volume_m3=5e-3)

등온 액체 포트 A의 축압기다. 전체 용적 Vₜ에서 최소 기체 용적을 빼면 액체 용량 V꜀이다.
압력 p = p₀ (Vₜ/(Vₜ − V))ⁿ + K (V − clamp(V, 0, V꜀)) [Pa]이다.
질량 m = ρ(p)V [kg]에 대해 dm/dt = ṁ_A이며 비압축성 모드에서는 ρ(p₀)를 쓴다.
"""
const GasChargedAccumulatorIL = AccumulatorIL{AccumulatorGasIL}

"""
    SpringLoadedAccumulatorIL(; capacity_m3=8e-3, preload_pressure_Pa=1e6, full_pressure_Pa=3e6,
        stiffness_Pa_m3=1e10, dynamic_compressibility=true, initial_volume_m3=5e-3)

등온 액체 포트 A에 연결한다. 스프링 압력은 p₀ + (p₁ − p₀) V/V꜀ [Pa]이다.
범위를 벗어난 체적에는 K (V − clamp(V, 0, V꜀))를 더한다. dm/dt = ṁ_A [kg/s]이다.
"""
const SpringLoadedAccumulatorIL = AccumulatorIL{AccumulatorSpringIL}

function accumulator_il(load, capacity, preload, stiffness, dynamic_compressibility, initial_volume)
    stop = positive_liquid_parameter(stiffness, :stiffness_Pa_m3)
    compressible = liquid_flag(dynamic_compressibility, :dynamic_compressibility)
    start = liquid_parameter(initial_volume, :initial_volume_m3)
    if start < 0 || start > capacity
        throw(ArgumentError("initial_volume_m3 must be between zero and the liquid capacity"))
    end
    return AccumulatorIL(load, capacity, preload, stop, compressible, start, DEFAULT_ISOTHERMAL_LIQUID)
end

function GasChargedAccumulatorIL(; total_volume_m3=8e-3, dead_volume_m3=4e-5, precharge_pressure_Pa=1e6,
        polytropic_index=1.4, stiffness_Pa_m3=1e10, dynamic_compressibility=true, initial_volume_m3=5e-3)
    total = positive_liquid_parameter(total_volume_m3, :total_volume_m3)
    dead = positive_liquid_parameter(dead_volume_m3, :dead_volume_m3)
    if dead >= total || total - dead >= total
        throw(ArgumentError("dead_volume_m3 must be less than total_volume_m3"))
    end
    pressure = positive_liquid_parameter(precharge_pressure_Pa, :precharge_pressure_Pa)
    exponent = positive_liquid_parameter(polytropic_index, :polytropic_index)
    load = AccumulatorGasIL(total, exponent)
    return accumulator_il(load, total - dead, pressure, stiffness_Pa_m3, dynamic_compressibility, initial_volume_m3)
end

function SpringLoadedAccumulatorIL(; capacity_m3=8e-3, preload_pressure_Pa=1e6, full_pressure_Pa=3e6,
        stiffness_Pa_m3=1e10, dynamic_compressibility=true, initial_volume_m3=5e-3)
    capacity = positive_liquid_parameter(capacity_m3, :capacity_m3)
    preload = positive_liquid_parameter(preload_pressure_Pa, :preload_pressure_Pa)
    full = positive_liquid_parameter(full_pressure_Pa, :full_pressure_Pa)
    if full <= preload
        throw(ArgumentError("full_pressure_Pa must exceed preload_pressure_Pa"))
    end
    load = AccumulatorSpringIL((full - preload) / capacity)
    return accumulator_il(load, capacity, preload, stiffness_Pa_m3, dynamic_compressibility, initial_volume_m3)
end

function with_domain_parameters(component::AccumulatorIL, parameters)
    fluid = parameters[1]
    if component.preload_Pa < fluid.minimum_pressure_Pa
        throw(ArgumentError("accumulator preload is below the liquid pressure range"))
    end
    return AccumulatorIL(component.load, component.capacity_m3, component.preload_Pa,
        component.stiffness_Pa_m3, component.compressible, component.initial_volume_m3, fluid)
end

port_domains(::AccumulatorIL) = (IsothermalLiquid,)
component_states(::AccumulatorIL) = 1
component_internals(::AccumulatorIL) = 1

@inline function accumulator_load(load::AccumulatorGasIL, preload, volume)
    gas = load.total_m3 - volume
    if gas <= 0
        throw(DomainError(volume, "the accumulator gas requires positive volume"))
    end
    pressure = preload * (load.total_m3 / gas)^load.exponent
    return pressure, load.exponent * pressure / gas
end

@inline function accumulator_load(load::AccumulatorSpringIL, preload, volume)
    return preload + load.slope_Pa_m3 * volume, load.slope_Pa_m3
end

# 0과 액체 용량에서 압력은 연속이고, 지지대가 닿으면 기울기가 커진다.
@inline function accumulator_pressure_il(component, volume)
    pressure, slope = accumulator_load(component.load, component.preload_Pa, volume)
    if volume <= 0 || volume >= component.capacity_m3
        penetration = volume - clamp(volume, 0.0, component.capacity_m3)
        pressure += component.stiffness_Pa_m3 * penetration
        slope += component.stiffness_Pa_m3
    end
    return pressure, slope
end

function initial_states(component::AccumulatorIL)
    volume = component.initial_volume_m3
    pressure, _ = accumulator_pressure_il(component, volume)
    density = liquid_density(component.fluid, component.compressible ? pressure : component.preload_Pa)
    return [volume * density]
end

# 질량 보존식 m = ρ(p(V))V를 푼다. 초기 추정이 끝 접촉을 넘더라도 구간 밖으로 가지 않는다.
function accumulator_volume_il(component, mass)
    if !isfinite(mass)
        throw(DomainError(mass, "accumulator mass must be finite"))
    end
    fluid = component.fluid
    nominal = liquid_density(fluid, component.preload_Pa)
    if !component.compressible || mass == 0
        return mass / nominal
    end
    minimum_density = liquid_density(fluid, fluid.minimum_pressure_Pa)
    if mass > 0
        lower = 0.0
        upper = mass / nominal
        if component.load isa AccumulatorGasIL
            upper = min(upper, prevfloat(component.load.total_m3))
        end
    else
        lower = mass / minimum_density
        upper = mass / nominal
    end
    volume = min(upper, component.capacity_m3)
    for iteration in 1:64
        pressure, stiffness = accumulator_pressure_il(component, volume)
        density = liquid_density(fluid, pressure)
        residual = volume * density - mass
        if abs(residual) <= 16 * eps(abs(mass))
            return volume
        end
        if residual > 0
            upper = volume
        else
            lower = volume
        end
        derivative = density + volume * liquid_density_slope(fluid, pressure) * stiffness
        trial = volume - residual / derivative
        if trial <= lower || trial >= upper || !isfinite(trial) || derivative <= 0
            trial = (lower + upper) / 2
        end
        if trial == volume
            # 큰 압력 기울기에서는 체적 한 비트의 변화가 질량의 여러 비트에 해당한다.
            if isfinite(derivative) && abs(residual) <= 4 * abs(derivative) * eps(abs(volume))
                return volume
            end
            break
        end
        volume = trial
    end
    throw(NuriCore.ConvergenceError("등온 액체 축압기의 질량에서 체적을 구하지 못했습니다."))
end

@inline function evaluate!(residual, jacobian, component::AccumulatorIL, view, point, mode)
    volume = accumulator_volume_il(component, state(point, view, 1))
    pressure, _ = accumulator_pressure_il(component, volume)
    return evaluate_across_source!(residual, jacobian, view, point, pressure)
end

@inline function state_derivatives!(dx, ::AccumulatorIL, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1)
    return nothing
end

function component_outputs!(outputs, component::AccumulatorIL, view, point, mode)
    pressure = across(point, view, 1)
    if !isfinite(pressure) || pressure < component.fluid.minimum_pressure_Pa
        throw(DomainError(pressure, "accumulator pressure below liquid range"))
    end
    return nothing
end

register_network_component!("gas_charged_accumulator_il", GasChargedAccumulatorIL,
    (capacity=:total_volume_m3, dead_volume=:dead_volume_m3, p_precharge=:precharge_pressure_Pa,
        k_sh=:polytropic_index, stiff_coeff=:stiffness_Pa_m3, dynamic_compressibility=:dynamic_compressibility,
        liquid_volume=:initial_volume_m3))
register_network_component!("spring_loaded_accumulator_il", SpringLoadedAccumulatorIL,
    (capacity=:capacity_m3, p_preload=:preload_pressure_Pa, p_max=:full_pressure_Pa, stiff_coeff=:stiffness_Pa_m3,
        dynamic_compressibility=:dynamic_compressibility, liquid_volume=:initial_volume_m3))
