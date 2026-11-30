# 직선·회전 Hard Stop의 모드별 힘과 모드를 떠나는 조건을 정의한다.

function validate_hard_stop_parameters(model, upper_bound, lower_bound, upper_stiffness, lower_stiffness,
        upper_damping, lower_damping, transition)
    if !isa(model, Symbol) || model ∉ (:smooth, :full_undamped, :full_damped)
        throw(ArgumentError("model must be :smooth, :full_undamped, or :full_damped"))
    end
    if lower_bound >= upper_bound
        throw(ArgumentError("lower bound must be less than upper bound"))
    end
    if upper_stiffness < 0 || lower_stiffness < 0
        throw(ArgumentError("contact stiffness must be nonnegative"))
    end
    if upper_damping < 0 || lower_damping < 0
        throw(ArgumentError("contact damping must be nonnegative"))
    end
    if model == :smooth && transition <= 0
        throw(ArgumentError("transition width must be positive for :smooth"))
    end
    return nothing
end

"""
    TranslationalHardStop(; upper_bound_m=0.1, lower_bound_m=-0.1, model=:smooth,
                          upper_stiffness_N_m=1e6, lower_stiffness_N_m=1e6,
                          upper_damping_N_s_m=150, lower_damping_N_s_m=150,
                          transition_m=1e-4, initial_position_m=0)

직선 포트 순서는 (R, C)이다. 상대 위치 x [m]의 미분은 v = v_R − v_C [m/s]다.
자유 구간의 힘은 0이고, 접촉 시 R에서 C로 전달하는 힘은
F = k (x − x_경계) + D v [N]이다. 강성 k의 단위는 N/m, 감쇠 D의 단위는 N·s/m다.
`:smooth`는 경계 안쪽을 향하는 힘만 전달한다. 전이 폭 δ [m]에서는
힘에 3d² − 2d³을 곱하며, d = |x − x_경계|/δ이다.
`:full_undamped`는 벽으로 진입할 때만 감쇠를 적용하고,
`:full_damped`는 접촉이 끝날 때까지 감쇠를 적용한다.
"""
struct TranslationalHardStop <: Component
    model::Symbol
    upper_bound::Float64
    lower_bound::Float64
    upper_stiffness::Float64
    lower_stiffness::Float64
    upper_damping::Float64
    lower_damping::Float64
    transition::Float64
    initial_position::Float64

    function TranslationalHardStop(; upper_bound_m=0.1, lower_bound_m=-0.1, model=:smooth,
            upper_stiffness_N_m=1e6, lower_stiffness_N_m=1e6,
            upper_damping_N_s_m=150, lower_damping_N_s_m=150, transition_m=1e-4, initial_position_m=0)
        upper_bound = finite_mechanical_parameter(upper_bound_m, :upper_bound_m)
        lower_bound = finite_mechanical_parameter(lower_bound_m, :lower_bound_m)
        upper_stiffness = finite_mechanical_parameter(upper_stiffness_N_m, :upper_stiffness_N_m)
        lower_stiffness = finite_mechanical_parameter(lower_stiffness_N_m, :lower_stiffness_N_m)
        upper_damping = finite_mechanical_parameter(upper_damping_N_s_m, :upper_damping_N_s_m)
        lower_damping = finite_mechanical_parameter(lower_damping_N_s_m, :lower_damping_N_s_m)
        transition = finite_mechanical_parameter(transition_m, :transition_m)
        initial_position = finite_mechanical_parameter(initial_position_m, :initial_position_m)
        validate_hard_stop_parameters(model, upper_bound, lower_bound, upper_stiffness, lower_stiffness,
            upper_damping, lower_damping, transition)
        return new(model, upper_bound, lower_bound, upper_stiffness, lower_stiffness,
            upper_damping, lower_damping, transition, initial_position)
    end
end

"""
    RotationalHardStop(; upper_bound_rad=0.1, lower_bound_rad=-0.1, model=:smooth,
                       upper_stiffness_N_m_rad=1e6, lower_stiffness_N_m_rad=1e6,
                       upper_damping_N_m_s_rad=0.01, lower_damping_N_m_s_rad=0.01,
                       transition_rad=1e-3, initial_angle_rad=0)

회전 포트 순서는 (R, C)이다. 상대 각 x [rad]의 미분은 v = ω_R − ω_C [rad/s]다.
자유 구간의 토크는 0이고, 접촉 시 R에서 C로 전달하는 토크는
F = k (x − x_경계) + D v [N·m]이다. k의 단위는 N·m/rad, D의 단위는 N·m·s/rad다.
`:smooth`는 경계 안쪽을 향하는 토크만 전달한다. 전이 폭 δ [rad]에서는
토크에 3d² − 2d³을 곱하며, d = |x − x_경계|/δ이다.
`:full_undamped`는 벽으로 진입할 때만 감쇠를 적용하고,
`:full_damped`는 접촉이 끝날 때까지 감쇠를 적용한다.
"""
struct RotationalHardStop <: Component
    model::Symbol
    upper_bound::Float64
    lower_bound::Float64
    upper_stiffness::Float64
    lower_stiffness::Float64
    upper_damping::Float64
    lower_damping::Float64
    transition::Float64
    initial_position::Float64

    function RotationalHardStop(; upper_bound_rad=0.1, lower_bound_rad=-0.1, model=:smooth,
            upper_stiffness_N_m_rad=1e6, lower_stiffness_N_m_rad=1e6,
            upper_damping_N_m_s_rad=0.01, lower_damping_N_m_s_rad=0.01,
            transition_rad=1e-3, initial_angle_rad=0)
        upper_bound = finite_mechanical_parameter(upper_bound_rad, :upper_bound_rad)
        lower_bound = finite_mechanical_parameter(lower_bound_rad, :lower_bound_rad)
        upper_stiffness = finite_mechanical_parameter(upper_stiffness_N_m_rad, :upper_stiffness_N_m_rad)
        lower_stiffness = finite_mechanical_parameter(lower_stiffness_N_m_rad, :lower_stiffness_N_m_rad)
        upper_damping = finite_mechanical_parameter(upper_damping_N_m_s_rad, :upper_damping_N_m_s_rad)
        lower_damping = finite_mechanical_parameter(lower_damping_N_m_s_rad, :lower_damping_N_m_s_rad)
        transition = finite_mechanical_parameter(transition_rad, :transition_rad)
        initial_position = finite_mechanical_parameter(initial_angle_rad, :initial_angle_rad)
        validate_hard_stop_parameters(model, upper_bound, lower_bound, upper_stiffness, lower_stiffness,
            upper_damping, lower_damping, transition)
        return new(model, upper_bound, lower_bound, upper_stiffness, lower_stiffness,
            upper_damping, lower_damping, transition, initial_position)
    end
end

const MechanicalHardStop = Union{TranslationalHardStop, RotationalHardStop}

port_domains(::TranslationalHardStop) = (MechanicalTranslational, MechanicalTranslational)
port_domains(::RotationalHardStop) = (MechanicalRotational, MechanicalRotational)
component_states(::MechanicalHardStop) = 1
initial_states(component::MechanicalHardStop) = [component.initial_position]
is_linear(component::MechanicalHardStop) = component.model != :smooth

function component_guards(component::MechanicalHardStop)
    if component.model == :smooth
        return 3
    end
    return 2
end

function guard_directions(component::MechanicalHardStop)
    if component.model == :smooth
        return (1, 1, 1)
    end
    return (1, 1)
end

function initial_mode(component::MechanicalHardStop)
    x = component.initial_position
    if x >= component.upper_bound
        if component.model == :smooth && x >= component.upper_bound + component.transition
            return 3
        end
        return 1
    elseif x <= component.lower_bound
        if component.model == :smooth && x <= component.lower_bound - component.transition
            return -3
        end
        return -1
    end
    return 0
end

function next_mode(component::MechanicalHardStop, mode, guard)
    if mode == 0
        if guard == 1
            return 1
        elseif guard == 2
            return -1
        end
    elseif component.model == :smooth
        # 양의 모드는 위쪽, 음의 모드는 아래쪽이다.
        contact_mode = abs(mode)
        side = sign(mode)
        if guard == 1
            if contact_mode <= 2
                return 0
            end
            return mode - 2 * side
        elseif guard == 2 && contact_mode <= 2
            return mode + 2 * side
        elseif guard == 3
            if isodd(contact_mode)
                return mode + side
            end
            return mode - side
        end
    elseif guard == 1
        return 0
    elseif component.model == :full_undamped && guard == 2
        return 3 * sign(mode) - mode
    end
    # 비활성 감시 함수는 모드를 바꾸지 않는다.
    return mode
end

# 전이 구간의 무차원 삼차 가중치다. 시험 단계에서도 같은 다항식을 쓴다.
@inline function hard_stop_blend(distance_ratio)
    return 3 * distance_ratio^2 - 2 * distance_ratio^3
end

# 모드마다 흐름량을 상쇄 + G v로 나타낸다. x의 단위는 m 또는 rad다.
@inline function hard_stop_law(component, x, mode)
    if mode == 0
        return 0.0, 0.0
    end
    if component.model == :smooth
        if mode == 1
            displacement = x - component.upper_bound
            blend = hard_stop_blend(displacement / component.transition)
            return blend * component.upper_damping, blend * component.upper_stiffness * displacement
        elseif mode == 3
            return component.upper_damping, component.upper_stiffness * (x - component.upper_bound)
        elseif mode == -1
            blend = hard_stop_blend((component.lower_bound - x) / component.transition)
            return blend * component.lower_damping, blend * component.lower_stiffness * (x - component.lower_bound)
        elseif mode == -3
            return component.lower_damping, component.lower_stiffness * (x - component.lower_bound)
        end
        return 0.0, 0.0
    end
    if mode == 1
        return component.upper_damping, component.upper_stiffness * (x - component.upper_bound)
    elseif mode == -1
        return component.lower_damping, component.lower_stiffness * (x - component.lower_bound)
    elseif mode == 2
        return 0.0, component.upper_stiffness * (x - component.upper_bound)
    end
    return 0.0, component.lower_stiffness * (x - component.lower_bound)
end

@inline function evaluate!(residual, jacobian, component::MechanicalHardStop, view, point, mode)
    conductance, offset = hard_stop_law(component, state(point, view, 1), mode)
    return evaluate_dissipator!(residual, jacobian, view, point, conductance, offset)
end

@inline function state_derivatives!(dx, ::MechanicalHardStop, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end

# 매끄러운 모델의 감시 함수는 구간 경계 [m 또는 rad]와 힘·토크의 부호를 검사한다.
@inline function smooth_hard_stop_guards(component, x, relative_velocity, mode)
    upper_transition_end = component.upper_bound + component.transition
    lower_transition_end = component.lower_bound - component.transition
    if mode > 0
        upper_force = component.upper_stiffness * (x - component.upper_bound) +
            component.upper_damping * relative_velocity
        if mode == 1
            return component.upper_bound - x, x - upper_transition_end, -upper_force
        elseif mode == 2
            return component.upper_bound - x, x - upper_transition_end, upper_force
        elseif mode == 3
            return upper_transition_end - x, -1.0, -upper_force
        end
        return upper_transition_end - x, -1.0, upper_force
    end
    lower_force = component.lower_stiffness * (x - component.lower_bound) +
        component.lower_damping * relative_velocity
    if mode == -1
        return x - component.lower_bound, lower_transition_end - x, lower_force
    elseif mode == -2
        return x - component.lower_bound, lower_transition_end - x, -lower_force
    elseif mode == -3
        return x - lower_transition_end, -1.0, lower_force
    end
    return x - lower_transition_end, -1.0, -lower_force
end

@inline function hard_stop_guards(component, x, relative_velocity, mode)
    if mode == 0
        return x - component.upper_bound, component.lower_bound - x, -1.0
    elseif component.model == :smooth
        return smooth_hard_stop_guards(component, x, relative_velocity, mode)
    end
    if mode > 0
        boundary_guard = component.upper_bound - x
    else
        boundary_guard = x - component.lower_bound
    end
    if component.model == :full_damped
        return boundary_guard, -1.0, -1.0
    end
    # 감쇠 상태에서는 반발 속도, 비감쇠 상태에서는 진입 속도가 상승한다.
    if mode == 1 || mode == -2
        return boundary_guard, -relative_velocity, -1.0
    end
    return boundary_guard, relative_velocity, -1.0
end

@inline function guards!(guard_values, component::MechanicalHardStop, view, point, mode)
    x = state(point, view, 1)
    relative_velocity = across_difference(point, view)
    values = hard_stop_guards(component, x, relative_velocity, mode)
    for i in eachindex(view.guards)
        guard_values[view.guards[i]] = values[i]
    end
    return nothing
end
