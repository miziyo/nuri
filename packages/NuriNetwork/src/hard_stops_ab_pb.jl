# 한쪽 정지면이 있는 각도·위치 기반 Hard Stop의 접촉과 충돌을 정의한다.

function validate_ab_pb_hard_stop(model, stiffness, damping, transition, restitution, velocity_tolerance, force_tolerance)
    if !isa(model, Symbol) || model ∉ (:smooth, :full_undamped, :full_damped, :impact)
        throw(ArgumentError("model must be :smooth, :full_undamped, :full_damped, or :impact"))
    end
    if stiffness < 0
        throw(ArgumentError("contact stiffness must be nonnegative"))
    end
    if damping < 0
        throw(ArgumentError("contact damping must be nonnegative"))
    end
    if model == :smooth && transition <= 0
        throw(ArgumentError("transition width must be positive for :smooth"))
    end
    if restitution < 0 || restitution > 1
        throw(ArgumentError("restitution must be between 0 and 1"))
    end
    if velocity_tolerance < 0
        throw(ArgumentError("velocity tolerance must be nonnegative"))
    end
    if force_tolerance < 0
        throw(ArgumentError("release force or torque tolerance must be nonnegative"))
    end
    return nothing
end

"""
    RotationalHardStopAB(; model=:smooth, stiffness_N_m_rad=1e6, damping_N_m_s_rad=150,
                         transition_rad=1e-3, initial_angle_rad=0, restitution=0.7,
                         velocity_tolerance_rad_s=0.1, torque_tolerance_N_m=0.001)

간격 g = θ_F − θ_B [rad]를 상태로 두고 dg/dt = ω_F − ω_B = v_rel [rad/s]를 적분한다.
B에서 F로 흐르는 토크 [N·m]는 g > 0이면 0이고, 접촉하면 f = −k g − b v_rel이다.
k는 N·m/rad, b는 N·m·s/rad다. :smooth는 밀어내는 토크만 전달하며 전이 폭 δ [rad]
안에서는 3d² − 2d³ (d = −g/δ)를 곱한다. :full_undamped는 진입할 때만 감쇠하고
:full_damped는 접촉 내내 감쇠한다. :impact는 v_rel⁺ = −e v_rel⁻로 되맞추며,
허용 속도 [rad/s] 이하이거나 e = 0이면 붙고 당기는 토크가 허용 토크 [N·m]를 넘으면 떨어진다.

초기 간격의 기본값은 0 rad이고 nothing이면 다른 변위 연결로 정해진 간격을 사용한다.
Simscape와 달리 :impact는 첫 교차를 감지하려면 망에서 결정된 시작 간격이 양수여야 한다.
기본 간격 0으로 :impact 망을 조립하면 ArgumentError가 발생한다.
"""
struct RotationalHardStopAB <: Component
    model::Symbol
    stiffness::Float64
    damping::Float64
    transition::Float64
    initial_gap::Union{Nothing, Float64}
    restitution::Float64
    velocity_tolerance::Float64
    force_tolerance::Float64

    function RotationalHardStopAB(; model=:smooth, stiffness_N_m_rad=1e6, damping_N_m_s_rad=150,
            transition_rad=1e-3, initial_angle_rad=0, restitution=0.7, velocity_tolerance_rad_s=0.1,
            torque_tolerance_N_m=0.001)
        stiffness_N_m_rad = ab_rotational_parameter(stiffness_N_m_rad, :stiffness_N_m_rad)
        damping_N_m_s_rad = ab_rotational_parameter(damping_N_m_s_rad, :damping_N_m_s_rad)
        transition_rad = ab_rotational_parameter(transition_rad, :transition_rad)
        if initial_angle_rad !== nothing
            initial_angle_rad = ab_rotational_parameter(initial_angle_rad, :initial_angle_rad)
        end
        restitution = ab_rotational_parameter(restitution, :restitution)
        velocity_tolerance_rad_s = ab_rotational_parameter(velocity_tolerance_rad_s, :velocity_tolerance_rad_s)
        torque_tolerance_N_m = ab_rotational_parameter(torque_tolerance_N_m, :torque_tolerance_N_m)
        validate_ab_pb_hard_stop(model, stiffness_N_m_rad, damping_N_m_s_rad, transition_rad,
            restitution, velocity_tolerance_rad_s, torque_tolerance_N_m)
        return new(model, stiffness_N_m_rad, damping_N_m_s_rad, transition_rad, initial_angle_rad,
            restitution, velocity_tolerance_rad_s, torque_tolerance_N_m)
    end
end

"""
    TranslationalHardStopPB(; model=:smooth, stiffness_N_m=1e6, damping_N_s_m=150,
                            transition_m=1e-4, initial_length_m=0, restitution=0.7,
                            velocity_tolerance_m_s=0.001, force_tolerance_N=0.001)

간격 g = x_F − x_B [m]를 상태로 두고 dg/dt = v_F − v_B = v_rel [m/s]를 적분한다.
B에서 F로 흐르는 힘 [N]은 g > 0이면 0이고, 접촉하면 f = −k g − b v_rel이다.
k는 N/m, b는 N·s/m다. :smooth는 밀어내는 힘만 전달하며 전이 폭 δ [m]
안에서는 3d² − 2d³ (d = −g/δ)를 곱한다. :full_undamped는 진입할 때만 감쇠하고
:full_damped는 접촉 내내 감쇠한다. :impact는 v_rel⁺ = −e v_rel⁻로 되맞추며,
허용 속도 [m/s] 이하이거나 e = 0이면 붙고 당기는 힘이 허용 힘 [N]을 넘으면 떨어진다.

초기 간격의 기본값은 0 m이고 nothing이면 다른 변위 연결로 정해진 간격을 사용한다.
Simscape와 달리 :impact는 첫 교차를 감지하려면 망에서 결정된 시작 간격이 양수여야 한다.
기본 간격 0으로 :impact 망을 조립하면 ArgumentError가 발생한다.
"""
struct TranslationalHardStopPB <: Component
    model::Symbol
    stiffness::Float64
    damping::Float64
    transition::Float64
    initial_gap::Union{Nothing, Float64}
    restitution::Float64
    velocity_tolerance::Float64
    force_tolerance::Float64

    function TranslationalHardStopPB(; model=:smooth, stiffness_N_m=1e6, damping_N_s_m=150,
            transition_m=1e-4, initial_length_m=0, restitution=0.7, velocity_tolerance_m_s=0.001,
            force_tolerance_N=0.001)
        stiffness_N_m = pb_parameter(stiffness_N_m, :stiffness_N_m)
        damping_N_s_m = pb_parameter(damping_N_s_m, :damping_N_s_m)
        transition_m = pb_parameter(transition_m, :transition_m)
        initial_length_m = pb_initial_length(initial_length_m)
        restitution = pb_parameter(restitution, :restitution)
        velocity_tolerance_m_s = pb_parameter(velocity_tolerance_m_s, :velocity_tolerance_m_s)
        force_tolerance_N = pb_parameter(force_tolerance_N, :force_tolerance_N)
        validate_ab_pb_hard_stop(model, stiffness_N_m, damping_N_s_m, transition_m,
            restitution, velocity_tolerance_m_s, force_tolerance_N)
        return new(model, stiffness_N_m, damping_N_s_m, transition_m, initial_length_m,
            restitution, velocity_tolerance_m_s, force_tolerance_N)
    end
end

const ABPBHardStop = Union{RotationalHardStopAB, TranslationalHardStopPB}

port_domains(::RotationalHardStopAB) = (MechanicalRotationalAB, MechanicalRotationalAB)
port_domains(::TranslationalHardStopPB) = (MechanicalTranslationalPB, MechanicalTranslationalPB)
component_states(::ABPBHardStop) = 1
component_internals(component::ABPBHardStop) = Int(component.model == :impact)
is_linear(component::ABPBHardStop) = component.model != :smooth
initial_displacement_links(component::RotationalHardStopAB) = ab_angle_link(component.initial_gap)
initial_displacement_links(component::TranslationalHardStopPB) = pb_length_link(component.initial_gap)
reset_channel_velocity(::ABPBHardStop, channel, view, point) = pb_relative_velocity(point, view)

function initial_states(component::ABPBHardStop, port_displacements)
    gap = port_displacements[2] - port_displacements[1]
    if component.model == :impact && gap <= 0
        throw(ArgumentError("initial gap must be positive for :impact"))
    end
    return [gap]
end

function component_guards(component::ABPBHardStop)
    if component.model == :smooth
        return 3
    elseif component.model == :full_undamped
        return 2
    end
    return 1
end

crosses_from_rest(::ABPBHardStop) = true
guard_directions(component::ABPBHardStop) = ntuple(i -> 1, component_guards(component))

# 0은 자유 구간이다. 매끄러운 모델에서 1·2는 전이 구간, 3·4는 전이 폭 바깥이다.
# 홀수 모드는 밀어내는 힘이 걸리고 짝수 모드는 당기는 힘을 0으로 제한한다.
# 비감쇠 반발 모델에서 1은 감쇠 접촉, 2는 비감쇠 접촉이다.
function initial_mode(component::ABPBHardStop, port_displacements)
    gap = port_displacements[2] - port_displacements[1]
    if component.model == :impact
        return reset_free_mode(component)
    elseif gap > 0
        return 0
    elseif component.model == :smooth && gap <= -component.transition
        return 3
    end
    return 1
end

function next_mode(component::ABPBHardStop, mode, guard)
    if component.model == :impact
        return mode
    elseif mode == 0
        if guard == 1
            return 1
        end
    elseif component.model == :smooth
        if guard == 1
            if mode <= 2
                return 0
            end
            return mode - 2
        elseif guard == 2 && mode <= 2
            return mode + 2
        elseif guard == 3
            if isodd(mode)
                return mode + 1
            end
            return mode - 1
        end
    elseif guard == 1
        return 0
    elseif component.model == :full_undamped && guard == 2
        return 3 - mode
    end
    return mode
end

# `next_mode(::MechanicalHardStop, ...)`와 같은 까닭으로, 간격이 이미 열렸으면 자유 모드로 간다.
function next_mode(component::ABPBHardStop, mode, guard, view, point)
    new_mode = next_mode(component, mode, guard)
    if component.model != :impact && new_mode != 0 && state(point, view, 1) > 0
        return 0
    end
    return new_mode
end

# 접촉력 f = G(v_B − v_F) + offset에서 G와 offset을 구한다.
@inline function ab_pb_hard_stop_law(component, gap, mode)
    if mode == 0
        return 0.0, 0.0
    elseif component.model == :smooth
        if mode == 1
            blend = hard_stop_blend(-gap / component.transition)
            return blend * component.damping, blend * component.stiffness * (-gap)
        elseif mode == 3
            return component.damping, component.stiffness * (-gap)
        end
        return 0.0, 0.0
    elseif mode == 2
        return 0.0, component.stiffness * (-gap)
    end
    return component.damping, component.stiffness * (-gap)
end

@inline function evaluate!(residual, jacobian, component::ABPBHardStop, view, point, mode)
    if component.model == :impact
        return evaluate_impact_stop!(residual, jacobian, component, view, point, mode)
    end
    gap = state(point, view, 1)
    conductance, offset = ab_pb_hard_stop_law(component, gap, mode)
    return evaluate_dissipator!(residual, jacobian, view, point, conductance, offset)
end

@inline function state_derivatives!(dx, ::ABPBHardStop, view, point, mode)
    dx[view.states[1]] = pb_relative_velocity(point, view)
    return nothing
end

@inline function guards!(guard_values, component::ABPBHardStop, view, point, mode)
    gap = state(point, view, 1)
    boundary_index = view.guards[1]
    if component.model == :impact
        if mode == reset_free_mode(component)
            guard_values[boundary_index] = -gap
        elseif mode == 1
            guard_values[boundary_index] = -internal(point, view, 1) - component.force_tolerance
        else
            guard_values[boundary_index] = -1.0
        end
        return nothing
    end

    # 접촉 경계, 전이 폭, 비감쇠 전환을 모두 상승 교차로 감지한다.
    if mode == 0
        guard_values[boundary_index] = -gap
        for i in 2:length(view.guards)
            guard_values[view.guards[i]] = -1.0
        end
    elseif component.model == :smooth
        distance_from_transition = gap + component.transition
        if mode <= 2
            guard_values[boundary_index] = gap
            guard_values[view.guards[2]] = -distance_from_transition
        else
            guard_values[boundary_index] = distance_from_transition
            guard_values[view.guards[2]] = -1.0
        end
        relative_velocity = pb_relative_velocity(point, view)
        contact_flow = -component.stiffness * gap - component.damping * relative_velocity
        guard_values[view.guards[3]] = isodd(mode) ? -contact_flow : contact_flow
    else
        guard_values[boundary_index] = gap
        if component.model == :full_undamped
            relative_velocity = pb_relative_velocity(point, view)
            guard_values[view.guards[2]] = mode == 1 ? relative_velocity : -relative_velocity
        end
    end
    return nothing
end

function velocity_reset(component::ABPBHardStop, mode, guard, view, point)
    if component.model != :impact || guard != 1
        return nothing
    end
    free_mode = reset_free_mode(component)
    if mode == free_mode
        relative_velocity = reset_channel_velocity(component, 1, view, point)
        if relative_velocity < -component.velocity_tolerance && component.restitution > 0
            return free_mode, -component.restitution * relative_velocity, 0.0
        end
        return 1, 0.0, 0.0
    elseif mode == 1
        # 떨어질 때 양의 분리 속도를 주어 감시 함수가 바로 재진입하지 않게 한다.
        return free_mode, component.velocity_tolerance, nothing
    end
    return nothing
end
