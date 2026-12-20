# 504e 구형 유압 축압기. 액체 체적을 적분하고 양 끝의 침투와 유량으로 접촉압을 계산한다.
struct AccumulatorH{Load} <: Component
    load::Load
    capacity_m3::Float64
    preload_Pa::Float64
    stiffness_Pa_m3::Float64
    damping_Pa_s_m6::Float64
    initial_volume_m3::Float64
end

"""
    GasChargedAccumulatorH(; total_volume_m3=8e-3, dead_volume_m3=4e-5, precharge_pressure_Pa=1e6, ...)

구형 유압 포트 A의 가스 축압기. V̇ = q_A, 액체 한계 체적은 Vₜ − V_dead다.
접촉 전 게이지 압력은 (p₀ + p_atm)(Vₜ/(Vₜ − V))ⁿ − p_atm [Pa]이다.
"""
const GasChargedAccumulatorH = AccumulatorH{AccumulatorGasIL}

"""
    SpringLoadedAccumulatorH(; capacity_m3=8e-3, preload_pressure_Pa=1e6, full_pressure_Pa=3e6, ...)

구형 유압 포트 A의 스프링 축압기. V̇ = q_A, 스프링 압력은 p₀ + (p₁ − p₀) V/V꜀ [Pa]이다.
행정 밖에서 접촉 강성이 작용한다. 더 깊이 침투할 때만 유량에 비례하는 감쇠를 더한다.
"""
const SpringLoadedAccumulatorH = AccumulatorH{AccumulatorSpringIL}

function GasChargedAccumulatorH(; total_volume_m3=8e-3, dead_volume_m3=4e-5, precharge_pressure_Pa=1e6,
        polytropic_index=1.4, stiffness_Pa_m3=1e10, damping_Pa_s_m6=1e10, initial_volume_m3=5e-3)
    preload = nonnegative_valve_parameter(precharge_pressure_Pa, :precharge_pressure_Pa)
    # 다방 압축식에는 절대 압력을 넣고, 포트에 돌려줄 때만 대기압을 뺀다.
    base = GasChargedAccumulatorIL(; total_volume_m3, dead_volume_m3, polytropic_index,
        precharge_pressure_Pa=preload + HYDRAULIC_ATMOSPHERIC_PRESSURE_PA, stiffness_Pa_m3, initial_volume_m3)
    return hydraulic_accumulator(base, damping_Pa_s_m6)
end

function SpringLoadedAccumulatorH(; capacity_m3=8e-3, preload_pressure_Pa=1e6, full_pressure_Pa=3e6,
        stiffness_Pa_m3=1e10, damping_Pa_s_m6=1e10, initial_volume_m3=5e-3)
    base = SpringLoadedAccumulatorIL(; capacity_m3, preload_pressure_Pa, full_pressure_Pa,
        stiffness_Pa_m3, initial_volume_m3)
    return hydraulic_accumulator(base, damping_Pa_s_m6)
end

function hydraulic_accumulator(base, damping_Pa_s_m6)
    damping = nonnegative_valve_parameter(damping_Pa_s_m6, :damping_Pa_s_m6)
    return AccumulatorH(base.load, base.capacity_m3, base.preload_Pa, base.stiffness_Pa_m3,
        damping, base.initial_volume_m3)
end

port_domains(::AccumulatorH) = (Hydraulic,)
component_states(::AccumulatorH) = 1
component_internals(::AccumulatorH) = 1
initial_states(component::AccumulatorH) = [component.initial_volume_m3]
is_linear(::AccumulatorH) = false

@inline function hydraulic_accumulator_pressure(component, volume, flow)
    pressure, _ = accumulator_load(component.load, component.preload_Pa, volume)
    if component isa GasChargedAccumulatorH
        pressure -= HYDRAULIC_ATMOSPHERIC_PRESSURE_PA
    end
    depth = volume - clamp(volume, 0.0, component.capacity_m3)
    resistance = depth * flow > 0 ? component.damping_Pa_s_m6 * abs(depth) : 0.0
    return pressure + component.stiffness_Pa_m3 * depth + resistance * flow, resistance
end

# 희소 구조 기록기는 상태에 1 m³ 이상을 더한 탐색값을 쓴다. 압력식을 풀지 않고
# 가능한 유량·압력 결합만 기록해 실제 체적의 물리 범위 검사는 그대로 둔다.
@inline function evaluate!(residual, jacobian::JacobianPatternRecorder, component::AccumulatorH, view, point, mode)
    evaluate_across_source!(residual, jacobian, view, point, 0.0)
    row = view.internals[1]
    add_jacobian!(jacobian, row, row, -component.damping_Pa_s_m6)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::AccumulatorH, view, point, mode)
    pressure, resistance = hydraulic_accumulator_pressure(component, state(point, view, 1), internal(point, view, 1))
    evaluate_across_source!(residual, jacobian, view, point, pressure)
    row = view.internals[1]
    add_jacobian!(jacobian, row, row, -resistance)
    return nothing
end

@inline function state_derivatives!(dx, ::AccumulatorH, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1)
    return nothing
end

function component_outputs!(outputs, ::AccumulatorH, view, point, mode)
    pressure = across(point, view, 1)
    if !isfinite(pressure) || pressure <= -HYDRAULIC_ATMOSPHERIC_PRESSURE_PA
        throw(DomainError(pressure, "hydraulic accumulator requires positive absolute pressure"))
    end
    return nothing
end

register_network_component!("gas_charged_accumulator_h", GasChargedAccumulatorH,
    (capacity=:total_volume_m3, dead_volume=:dead_volume_m3, pr_preload=:precharge_pressure_Pa,
        k_sh=:polytropic_index, stiff_coeff=:stiffness_Pa_m3, penetr_coeff=:damping_Pa_s_m6,
        liquid_volume=:initial_volume_m3))
register_network_component!("spring_loaded_accumulator_h", SpringLoadedAccumulatorH,
    (capacity=:capacity_m3, pr_preload=:preload_pressure_Pa, pr_max=:full_pressure_Pa,
        stiff_coeff=:stiffness_Pa_m3, penetr_coeff=:damping_Pa_s_m6, fluid_volume=:initial_volume_m3))
