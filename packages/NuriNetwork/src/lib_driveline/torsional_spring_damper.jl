# Driveline Torsional Spring-Damper: 백래시가 있는 비틀림 스프링과 감쇠기를 조립한다.

"""
    TorsionalSpringDamper(; stiffness_N_m_rad=1e4, damping_N_m_s_rad=10, backlash_rad=0,
                          initial_deflection_rad=0)

Simscape Driveline Torsional Spring-Damper. 포트는 (B, F)다. 비틀림 각 φ [rad]를 상태로 두고
dφ/dt = ω = ω_B − ω_F [rad/s]다. 전체 백래시 b [rad]의 절반을 h = b/2라 하면 전달 토크 τ [N·m]는

- φ > h (모드 +1): τ = k (φ − h) + c ω
- |φ| ≤ h (모드 0): τ = 0
- φ < −h (모드 −1): τ = k (φ + h) + c ω

이다. 강성 k [N·m/rad]는 양수, 감쇠 c [N·m·s/rad]와 백래시 b는 0 이상이다.
b > 0이면 감시 함수 g₁ = φ − h, g₂ = φ + h가 양쪽 방향 교차로 모드를 바꾼다.
b = 0이면 감시 함수가 없고 τ = k φ + c ω다 (모드 +1).
"""
struct TorsionalSpringDamper <: Component
    stiffness_N_m_rad::Float64
    damping_N_m_s_rad::Float64
    backlash_rad::Float64
    initial_deflection_rad::Float64

    function TorsionalSpringDamper(; stiffness_N_m_rad=1e4, damping_N_m_s_rad=10, backlash_rad=0,
                                   initial_deflection_rad=0)
        stiffness_N_m_rad = finite_mechanical_parameter(stiffness_N_m_rad, :stiffness_N_m_rad)
        if stiffness_N_m_rad <= 0
            throw(ArgumentError("stiffness_N_m_rad must be positive"))
        end
        damping_N_m_s_rad = finite_mechanical_parameter(damping_N_m_s_rad, :damping_N_m_s_rad)
        if damping_N_m_s_rad < 0
            throw(ArgumentError("damping_N_m_s_rad must be nonnegative"))
        end
        backlash_rad = finite_mechanical_parameter(backlash_rad, :backlash_rad)
        if backlash_rad < 0
            throw(ArgumentError("backlash_rad must be nonnegative"))
        end
        initial_deflection_rad = finite_mechanical_parameter(initial_deflection_rad, :initial_deflection_rad)
        return new(stiffness_N_m_rad, damping_N_m_s_rad, backlash_rad, initial_deflection_rad)
    end
end

port_domains(::TorsionalSpringDamper) = (MechanicalRotational, MechanicalRotational)
component_states(::TorsionalSpringDamper) = 1
initial_states(component::TorsionalSpringDamper) = [component.initial_deflection_rad]

function component_guards(component::TorsionalSpringDamper)
    if component.backlash_rad > 0
        return 2
    end
    return 0
end

function guard_directions(component::TorsionalSpringDamper)
    if component.backlash_rad > 0
        return (0, 0)
    end
    return ()
end

# 비틀림 각 φ [rad]에 맞는 모드 (+1 접촉, 0 백래시 안, −1 반대쪽 접촉)를 정한다.
function torsional_contact_mode(component::TorsionalSpringDamper, deflection_rad)
    half_backlash_rad = component.backlash_rad / 2
    if component.backlash_rad == 0
        return 1
    end
    if deflection_rad > half_backlash_rad
        return 1
    end
    if deflection_rad < -half_backlash_rad
        return -1
    end
    return 0
end

initial_mode(component::TorsionalSpringDamper) = torsional_contact_mode(component, component.initial_deflection_rad)

function settled_mode(component::TorsionalSpringDamper, view, point, mode)
    return torsional_contact_mode(component, state(point, view, 1))
end

function next_mode(::TorsionalSpringDamper, mode, guard)
    # g₁ = φ − h를 지나면 +1 접촉과 백래시 안을 오간다.
    if guard == 1
        if mode == 1
            return 0
        end
        return 1
    end
    # g₂ = φ + h를 지나면 −1 접촉과 백래시 안을 오간다.
    if mode == -1
        return 0
    end
    return -1
end

@inline function guards!(values, component::TorsionalSpringDamper, view, point, mode)
    half_backlash_rad = component.backlash_rad / 2
    deflection_rad = state(point, view, 1)
    values[view.guards[1]] = deflection_rad - half_backlash_rad
    values[view.guards[2]] = deflection_rad + half_backlash_rad
    return nothing
end

@inline function evaluate!(residual, jacobian, component::TorsionalSpringDamper, view, point, mode)
    if mode == 0
        # 백래시 안에서는 토크를 전달하지 않는다.
        return evaluate_dissipator!(residual, jacobian, view, point, 0.0, 0.0)
    end
    half_backlash_rad = component.backlash_rad / 2
    deflection_rad = state(point, view, 1)
    # 접촉 쪽 끝에서 잰 변형 φ ∓ h.
    contact_deflection_rad = deflection_rad - mode * half_backlash_rad
    spring_torque_N_m = component.stiffness_N_m_rad * contact_deflection_rad
    return evaluate_dissipator!(residual, jacobian, view, point, component.damping_N_m_s_rad, spring_torque_N_m)
end

@inline function state_derivatives!(dx, ::TorsionalSpringDamper, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end
