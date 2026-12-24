# 작업 312z: Simplified Generator (ee_lib/Electromechanical/Simplified Generator).
#
# 식 출처: PC Simscape (R2026a) 측정 docs/problems/312z-pc-probe.md 2절 (블록 원본은 열지 않음).

"""
    SimplifiedGenerator(; rated_power_VA=100e3, rated_frequency_Hz=60, line_voltage_V=480, impedance=:x_r_ratio,
        short_circuit_power_VA=1e6, x_r_ratio=15, resistance_Ohm=0.0153, inductance_H=0.61e-3, efficiency=0.95,
        droop_gain=0.1, droop_time_constant_s=0.01, power_time_constant_s=1e-3, inertia_kg_m2=1, damping_N_m_s_rad=0,
        initial_speed_rad_s=0, initial_angle_rad=0, initial_currents_A=[0, 0, 0], instrumented=false)

Simscape Simplified Generator (펼친 포트)다. 포트 (R, C, a, b, c, n): 회전자, 케이스, 세 상, 중성점. 입력 P_ref는 정격 전력
S에 대한 비율 (pu)이다. 상 전류 i_k는 단자에서 밖으로 나가는 쪽이 양수다. 축 속도 ω = ω_R − ω_C, τ는 밖에서 R 포트로
축에 주는 토크다.

    e_k = √(2/3) V_LL cos(θ − (k − 1) 2π/3)          (b는 −120°, c는 +120°, 크기 일정)
    L di_k/dt = e_k − (v_k − v_n) − R i_k
    T_m dP_f/dt = Σ (v_k − v_n) i_k − P_f
    T_e = P_f/(η (ω + 0.01 rad/s)),   p_m = τ ω/S
    T_d dδ/dt = F_droop (P_ref − p_m) − δ
    dθ/dt = ω₀ (1 + δ),   ω₀ = 2π f₀
    J dω/dt = τ − T_e − D ω

`impedance=:x_r_ratio`이면 Z = V_LL²/S_sc, R = Z/√(1 + (X/R)²), L = (X/R) R/ω₀다. `:series_rl`이면 R, L을 그대로 쓴다.
상태는 (i_a, i_b, i_c, P_f, δ, θ, ω)다. 전기 주파수는 축 속도와 무관하다 (드룹으로만 정해진다). 0.01 rad/s는 ω가 음수일
때도 더한다 (PC 측정). 블록 안에 원동기 토크는 없다.
Simscape는 θ의 시작값을 시작 풀이에서 정한다 (기록마다 −π/6, π/6, 0으로 달랐다). 여기서는 `initial_angle_rad`로 준다.
`instrumented=true`이면 출력 (e_a, e_b, e_c [V], ω [rad/s], τ [N·m], T_e [N·m], P_f [W], p_m [pu], δ [pu], θ [rad])을 낸다.
"""
struct SimplifiedGenerator <: Component
    rated_power_VA::Float64
    angular_frequency_rad_s::Float64
    peak_phase_V::Float64
    resistance_Ohm::Float64
    inductance_H::Float64
    efficiency::Float64
    droop_gain::Float64
    droop_time_constant_s::Float64
    power_time_constant_s::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
    instrumented::Bool
end

function SimplifiedGenerator(; rated_power_VA=100e3, rated_frequency_Hz=60, line_voltage_V=480, impedance=:x_r_ratio,
        short_circuit_power_VA=1e6, x_r_ratio=15, resistance_Ohm=0.0153, inductance_H=0.61e-3, efficiency=0.95,
        droop_gain=0.1, droop_time_constant_s=0.01, power_time_constant_s=1e-3, inertia_kg_m2=1, damping_N_m_s_rad=0,
        initial_speed_rad_s=0, initial_angle_rad=0, initial_currents_A=[0, 0, 0], instrumented=false)
    omega = 2pi * ee_positive_parameter(rated_frequency_Hz, :rated_frequency_Hz)
    line_V = ee_positive_parameter(line_voltage_V, :line_voltage_V)
    if impedance == :x_r_ratio
        impedance_Ohm = line_V^2 / ee_positive_parameter(short_circuit_power_VA, :short_circuit_power_VA)
        ratio = ee_positive_parameter(x_r_ratio, :x_r_ratio)
        series_Ohm = impedance_Ohm / sqrt(1 + ratio^2)
        series_H = ratio * series_Ohm / omega
    elseif impedance == :series_rl
        series_Ohm = ee_positive_parameter(resistance_Ohm, :resistance_Ohm)
        series_H = ee_positive_parameter(inductance_H, :inductance_H)
    else
        throw(ArgumentError("impedance must be :x_r_ratio or :series_rl"))
    end
    eta = ee_positive_parameter(efficiency, :efficiency)
    if eta > 1
        throw(ArgumentError("efficiency must not exceed 1"))
    end
    currents = Float64.(collect(initial_currents_A))
    if length(currents) != 3 || !all(isfinite, currents)
        throw(ArgumentError("initial_currents_A must be three finite values"))
    end
    states = vcat(currents, [0.0, 0.0, finite_electrical_parameter(initial_angle_rad, :initial_angle_rad),
        finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s)])
    return SimplifiedGenerator(ee_positive_parameter(rated_power_VA, :rated_power_VA), omega, sqrt(2 / 3) * line_V,
        series_Ohm, series_H, eta, ee_nonnegative_parameter(droop_gain, :droop_gain),
        ee_positive_parameter(droop_time_constant_s, :droop_time_constant_s),
        ee_positive_parameter(power_time_constant_s, :power_time_constant_s),
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2), ee_nonnegative_parameter(damping_N_m_s_rad,
            :damping_N_m_s_rad), states, Bool(instrumented))
end

port_domains(::SimplifiedGenerator) = (MechanicalRotational, MechanicalRotational, Electrical, Electrical, Electrical,
    Electrical)
component_inputs(::SimplifiedGenerator) = 1
component_states(::SimplifiedGenerator) = 7
# 내부 미지수: R 포트에서 부품으로 들어가는 토크 τ.
component_internals(::SimplifiedGenerator) = 1
momentum_states(::SimplifiedGenerator) = (7,)
initial_states(component::SimplifiedGenerator) = copy(component.initial_states)
component_outputs(component::SimplifiedGenerator) = component.instrumented ? 10 : 0
# 상태 미분식의 포트 전압·토크 계수가 상태 (전류, 축 속도)에 따라 바뀐다 (P_f, p_m 식).
has_state_dependent_coefficients(::SimplifiedGenerator) = true

const EE_GENERATOR_SPEED_OFFSET_RAD_S = 0.01

# 내부 전압 e_k [V].
@inline function ee_generator_internal_V(component::SimplifiedGenerator, angle_rad, k)
    return component.peak_phase_V * cos(angle_rad - (k - 1) * 2pi / 3)
end

@inline ee_generator_phase_V(point, view, k) = across(point, view, 2 + k) - across(point, view, 6)

@inline function ee_generator_electric_torque_N_m(component::SimplifiedGenerator, power_W, speed_rad_s)
    return power_W / (component.efficiency * (speed_rad_s + EE_GENERATOR_SPEED_OFFSET_RAD_S))
end

@inline function evaluate!(residual, jacobian, component::SimplifiedGenerator, view, point, mode)
    # 상 전류는 단자에서 나가고 중성점으로 돌아온다.
    total_A = 0.0
    for k in 1:3
        current_A = state(point, view, k)
        add_flow!(residual, view, 2 + k, -current_A)
        total_A += current_A
    end
    add_flow!(residual, view, 6, total_A)
    return ee_stamp_rotor!(residual, jacobian, view, point, 2, 1, 1, 7)
end

@inline function state_derivatives!(dx, component::SimplifiedGenerator, view, point, mode)
    angle_rad = state(point, view, 6)
    power_W = 0.0
    for k in 1:3
        current_A = state(point, view, k)
        phase_V = ee_generator_phase_V(point, view, k)
        dx[view.states[k]] = (ee_generator_internal_V(component, angle_rad, k) - phase_V -
            component.resistance_Ohm * current_A) / component.inductance_H
        power_W += phase_V * current_A
    end
    filtered_W = state(point, view, 4)
    droop = state(point, view, 5)
    speed_rad_s = state(point, view, 7)
    shaft_N_m = internal(point, view, 1)
    electric_N_m = ee_generator_electric_torque_N_m(component, filtered_W, speed_rad_s)
    mechanical_pu = shaft_N_m * speed_rad_s / component.rated_power_VA
    dx[view.states[4]] = (power_W - filtered_W) / component.power_time_constant_s
    dx[view.states[5]] = (component.droop_gain * (input(point, view, 1) - mechanical_pu) - droop) /
        component.droop_time_constant_s
    dx[view.states[6]] = component.angular_frequency_rad_s * (1 + droop)
    dx[view.states[7]] = ee_rotor_acceleration(-electric_N_m, speed_rad_s, shaft_N_m, component.inertia_kg_m2,
        component.damping_N_m_s_rad)
    return nothing
end

@inline function component_outputs!(y, component::SimplifiedGenerator, view, point, mode)
    if component.instrumented
        angle_rad = state(point, view, 6)
        speed_rad_s = state(point, view, 7)
        shaft_N_m = internal(point, view, 1)
        for k in 1:3
            y[view.outputs[k]] = ee_generator_internal_V(component, angle_rad, k)
        end
        y[view.outputs[4]] = speed_rad_s
        y[view.outputs[5]] = shaft_N_m
        y[view.outputs[6]] = ee_generator_electric_torque_N_m(component, state(point, view, 4), speed_rad_s)
        y[view.outputs[7]] = state(point, view, 4)
        y[view.outputs[8]] = shaft_N_m * speed_rad_s / component.rated_power_VA
        y[view.outputs[9]] = state(point, view, 5)
        y[view.outputs[10]] = angle_rad
    end
    return nothing
end
