# 작업 310m: Simscape Electrical Switched Reluctance Machine, Switched Reluctance Machine (Multi-Phase).
#
# 식 출처: MathWorks 문서 (www.mathworks.com/help/sps/ref/switchedreluctancemachine.html,
# switchedreluctancemachinemultiphase.html)의 매개변수식 (Specify parametric data, saturated flux linkage) 방식.

"""
    SwitchedReluctanceMachine(; phases=3, rotor_poles=nothing, resistance_Ohm=3, saturated_flux_Wb=0.43,
                              aligned_inductance_H=0.0046, unaligned_inductance_H=6.7e-4, inertia_kg_m2=0.1,
                              damping_N_m_s_rad=0, negative_current=:extend, initial_speed_rad_s=0,
                              initial_angle_rad=0)

Simscape Electrical Switched Reluctance Machine (`phases=3`, 회전자 극 기본 4)와
Switched Reluctance Machine (Multi-Phase) (`phases` 4, 5, 6, 회전자 극 기본 6)다.
포트 (a1, b1, …, a2, b2, …, R, C)로 상 k 권선은 k1에서 k2로 흐른다. 상 수 N, 회전자 극 N_r로

    θ_st = 2π/(N N_r),   θ_k = θ − (k − 1) θ_st   (θ = 0에서 a 상이 정렬)
    λ_k = λ_sat (1 − exp(−i_k f(θ_k))),   f(θ) = a + b cos(N_r θ),
    a = (L_max + L_min)/(2 λ_sat),   b = (L_max − L_min)/(2 λ_sat)
    dλ_k/dt = v_k − R i_k,   i_k = −ln(1 − λ_k/λ_sat)/f(θ_k)
    T_k = ∫₀^{i_k} ∂λ_k/∂θ di = ∂W'_k/∂θ,   W' = λ_sat i − (λ_sat/f)(1 − e^{−i f})
    J dω/dt = Σ T_k − B ω + τ,   dθ/dt = ω

이다. 상태는 권선 쇄교 자속 λ_k, ω = ω_R − ω_C, θ다. 음의 전류는 `negative_current`로 고른다:
`:extend` (기본, Simscape R2026a와 같음, PC 비교 170)는 위 식을 i < 0에 그대로 써서 포화하지 않는다.
`:mirror`는 λ(−i) = −λ(i)로 홀함수 확장한다 (철심 포화가 전류 방향과 무관한 물리 가정).
철손 (자화 저항, 철손 표), 열 포트, 기하·표 방식은 없다. λ_k ≥ λ_sat (`:mirror`는 |λ_k| ≥ λ_sat)이면 전류가
정의되지 않아 오류다.
"""
struct SwitchedReluctanceMachine <: Component
    phases::Int
    rotor_poles::Int
    mirror_negative::Bool
    resistance_Ohm::Float64
    saturated_flux_Wb::Float64
    mean_coefficient::Float64
    ripple_coefficient::Float64
    stroke_rad::Float64
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_states::Vector{Float64}
end

function SwitchedReluctanceMachine(; phases=3, rotor_poles=nothing, resistance_Ohm=3, saturated_flux_Wb=0.43,
                                   aligned_inductance_H=0.0046, unaligned_inductance_H=6.7e-4, inertia_kg_m2=0.1,
                                   damping_N_m_s_rad=0, negative_current=:extend, initial_speed_rad_s=0,
                                   initial_angle_rad=0)
    if phases ∉ (3, 4, 5, 6)
        throw(ArgumentError("phases must be 3, 4, 5 or 6"))
    end
    if negative_current ∉ (:extend, :mirror)
        throw(ArgumentError("negative_current must be :extend or :mirror"))
    end
    if rotor_poles === nothing
        rotor_poles = phases == 3 ? 4 : 6
    end
    if rotor_poles < 1 || rotor_poles != round(rotor_poles)
        throw(ArgumentError("rotor_poles must be a positive integer"))
    end
    flux_Wb = ee_positive_parameter(saturated_flux_Wb, :saturated_flux_Wb)
    aligned_H = ee_positive_parameter(aligned_inductance_H, :aligned_inductance_H)
    unaligned_H = ee_positive_parameter(unaligned_inductance_H, :unaligned_inductance_H)
    if unaligned_H >= aligned_H
        throw(ArgumentError("unaligned_inductance_H must be less than aligned_inductance_H"))
    end
    mean_coefficient = (aligned_H + unaligned_H) / (2 * flux_Wb)
    ripple_coefficient = (aligned_H - unaligned_H) / (2 * flux_Wb)
    stroke_rad = 2pi / (phases * rotor_poles)
    states = vcat(zeros(phases), finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s),
        finite_electrical_parameter(initial_angle_rad, :initial_angle_rad))
    return SwitchedReluctanceMachine(Int(phases), Int(rotor_poles), negative_current == :mirror, ee_positive_parameter(resistance_Ohm, :resistance_Ohm),
        flux_Wb, mean_coefficient, ripple_coefficient, stroke_rad, ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2),
        ee_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad), states)
end

function port_domains(component::SwitchedReluctanceMachine)
    return (ntuple(_ -> Electrical, 2 * component.phases)..., MechanicalRotational, MechanicalRotational)
end
component_states(component::SwitchedReluctanceMachine) = component.phases + 2
component_internals(::SwitchedReluctanceMachine) = 1
srm_speed_state(component::SwitchedReluctanceMachine) = component.phases + 1
momentum_states(component::SwitchedReluctanceMachine) = (srm_speed_state(component),)
initial_states(component::SwitchedReluctanceMachine) = copy(component.initial_states)
is_linear(::SwitchedReluctanceMachine) = false

"""
    srm_shape(component, phase_angle_rad)

f(θ) = a + b cos(N_r θ)와 ∂f/∂θ = −b N_r sin(N_r θ)를 돌려준다.
"""
function srm_shape(component::SwitchedReluctanceMachine, phase_angle_rad)
    electrical_rad = component.rotor_poles * phase_angle_rad
    shape = component.mean_coefficient + component.ripple_coefficient * cos(electrical_rad)
    slope = -component.ripple_coefficient * component.rotor_poles * sin(electrical_rad)
    return shape, slope
end

"""
    srm_current(component, flux_Wb, shape)

λ = λ_sat (1 − exp(−i f))의 역함수 i = −ln(1 − λ/λ_sat)/f. `:mirror`는 |λ|로 풀고 부호는 λ를 따른다.
"""
function srm_current(component::SwitchedReluctanceMachine, flux_Wb, shape)
    if component.mirror_negative
        ratio = abs(flux_Wb) / component.saturated_flux_Wb
    else
        ratio = flux_Wb / component.saturated_flux_Wb
    end
    if ratio >= 1
        throw(DomainError(flux_Wb, "flux linkage reached the saturated flux linkage"))
    end
    if component.mirror_negative
        return sign(flux_Wb) * (-log1p(-ratio) / shape)
    end
    return -log1p(-ratio) / shape
end

"""
    srm_phase_torque(component, current_A, shape, slope)

상 토크 T = ∂W'/∂θ = (∂f/∂θ) λ_sat [(1 − e^{−i f})/f² − i e^{−i f}/f] [N·m]. `:mirror`는 i 대신 |i| (짝함수)다.
"""
function srm_phase_torque(component::SwitchedReluctanceMachine, current_A, shape, slope)
    magnitude_A = component.mirror_negative ? abs(current_A) : current_A
    decay = exp(-magnitude_A * shape)
    coenergy_slope = component.saturated_flux_Wb * ((1 - decay) / shape^2 - magnitude_A * decay / shape)
    return slope * coenergy_slope
end

# 상 k의 전류 (상태 λ_k와 θ에서).
@inline function srm_phase_current(component::SwitchedReluctanceMachine, view, point, k)
    angle_rad = state(point, view, component.phases + 2)
    shape, _ = srm_shape(component, angle_rad - (k - 1) * component.stroke_rad)
    return srm_current(component, state(point, view, k), shape)
end

@inline function evaluate!(residual, jacobian, component::SwitchedReluctanceMachine, view, point, mode)
    for k in 1:component.phases
        current_A = srm_phase_current(component, view, point, k)
        add_flow!(residual, view, k, current_A)
        add_flow!(residual, view, component.phases + k, -current_A)
    end
    rotor_port = 2 * component.phases + 1
    return ee_stamp_rotor!(residual, jacobian, view, point, rotor_port + 1, rotor_port, 1, srm_speed_state(component))
end

@inline function state_derivatives!(dx, component::SwitchedReluctanceMachine, view, point, mode)
    speed_rad_s = state(point, view, srm_speed_state(component))
    angle_rad = state(point, view, component.phases + 2)
    torque_N_m = 0.0
    for k in 1:component.phases
        shape, slope = srm_shape(component, angle_rad - (k - 1) * component.stroke_rad)
        current_A = srm_current(component, state(point, view, k), shape)
        voltage_V = across(point, view, k) - across(point, view, component.phases + k)
        # dλ/dt = v − R i.
        dx[view.states[k]] = voltage_V - component.resistance_Ohm * current_A
        torque_N_m += srm_phase_torque(component, current_A, shape, slope)
    end
    dx[view.states[srm_speed_state(component)]] = ee_rotor_acceleration(torque_N_m, speed_rad_s, internal(point, view, 1),
        component.inertia_kg_m2, component.damping_N_m_s_rad)
    dx[view.states[component.phases + 2]] = speed_rad_s
    return nothing
end
