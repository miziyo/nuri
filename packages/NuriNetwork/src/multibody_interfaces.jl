# 1D 기계 회로망과 3D 기구의 관절을 잇는 부품 (병진, 회전)을 정의한다.
# 관절은 상대 속도 신호를 주고, 회로망은 관절에 걸 힘 또는 토크 신호를 돌려준다.

function velocity_filter_time(value)
    time_s = finite_mechanical_parameter(value, :velocity_filter_s)
    if time_s < 0
        throw(ArgumentError("velocity_filter_s must be nonnegative"))
    end
    return time_s
end

"""
    RotationalMultibodyInterface(; velocity_filter_s=0, initial_velocity_rad_s=0)

3D 기구의 회전 관절과 1D 회전 회로망을 잇는다 (Simscape의 Rotational Multibody Interface).
입력은 관절의 상대 각속도 w [rad/s], 출력은 관절에 걸 토크 t [N·m]다.
관절의 기준 쪽이 C, 종동 쪽이 R이다. q는 R에서 C로 부품을 지나는 토크다.

    ω_R − ω_C = w,   t = q

감쇠기 (계수 D) 하나를 R과 ground에 이으면 t = −D w다.

관성을 R에 바로 이으면 회로망은 dw/dt를 알아야 토크를 구할 수 있다. 입력 신호에는 dw/dt가 없으므로
`velocity_filter_s` τ > 0 [s]을 주어 1차로 거른 속도 w_f (부품 상태)를 쓴다.

    ω_R − ω_C = w_f,   dw_f/dt = (w − w_f)/τ,   w_f(0) = `initial_velocity_rad_s`

Simscape도 같은 경우에 τ = 1e-3 s (Solver Configuration 기본값)로 거른다. w_f(0)에는 관절의 시작 각속도를 준다.
거름은 근사다. 토크가 관성 J dw_f/dt로 늦게 전해지므로 해가 정확한 연결과 O(τ)만큼 다르다.
τ = 0 (기본)이면 거르지 않고 정확히 잇는다.
"""
struct RotationalMultibodyInterface <: Component
    velocity_filter_s::Float64
    initial_velocity_rad_s::Float64

    function RotationalMultibodyInterface(; velocity_filter_s=0, initial_velocity_rad_s=0)
        return new(velocity_filter_time(velocity_filter_s),
            finite_mechanical_parameter(initial_velocity_rad_s, :initial_velocity_rad_s))
    end
end

"""
    TranslationalMultibodyInterface(; velocity_filter_s=0, initial_velocity_m_s=0)

3D 기구의 직선 관절과 1D 병진 회로망을 잇는다 (Simscape의 Translational Multibody Interface).
입력은 관절의 상대 속도 v [m/s], 출력은 관절에 걸 힘 f [N]다.
관절의 기준 쪽이 C, 종동 쪽이 R이다. q는 R에서 C로 부품을 지나는 힘이다.

    v_R − v_C = v,   f = q

질량을 R에 바로 이으면 `velocity_filter_s` τ > 0 [s]을 준다 (이유는 `RotationalMultibodyInterface`와 같다).

    v_R − v_C = v_f,   dv_f/dt = (v − v_f)/τ,   v_f(0) = `initial_velocity_m_s`
"""
struct TranslationalMultibodyInterface <: Component
    velocity_filter_s::Float64
    initial_velocity_m_s::Float64

    function TranslationalMultibodyInterface(; velocity_filter_s=0, initial_velocity_m_s=0)
        return new(velocity_filter_time(velocity_filter_s),
            finite_mechanical_parameter(initial_velocity_m_s, :initial_velocity_m_s))
    end
end

const MultibodyInterface = Union{RotationalMultibodyInterface, TranslationalMultibodyInterface}

port_domains(::RotationalMultibodyInterface) = (MechanicalRotational, MechanicalRotational)
port_domains(::TranslationalMultibodyInterface) = (MechanicalTranslational, MechanicalTranslational)
component_internals(::MultibodyInterface) = 1
component_inputs(::MultibodyInterface) = 1
component_outputs(::MultibodyInterface) = 1

function filters_velocity(component::MultibodyInterface)
    return component.velocity_filter_s > 0
end

function component_states(component::MultibodyInterface)
    if filters_velocity(component)
        return 1
    end
    return 0
end

function initial_states(component::RotationalMultibodyInterface)
    if filters_velocity(component)
        return [component.initial_velocity_rad_s]
    end
    return Float64[]
end

function initial_states(component::TranslationalMultibodyInterface)
    if filters_velocity(component)
        return [component.initial_velocity_m_s]
    end
    return Float64[]
end

@inline function evaluate!(residual, jacobian, component::MultibodyInterface, view, point, mode)
    if filters_velocity(component)
        relative_velocity = state(point, view, 1)
    else
        relative_velocity = input(point, view, 1)
    end
    return evaluate_across_source!(residual, jacobian, view, point, relative_velocity)
end

@inline function state_derivatives!(dx, component::MultibodyInterface, view, point, mode)
    if filters_velocity(component)
        dx[view.states[1]] = (input(point, view, 1) - state(point, view, 1)) / component.velocity_filter_s
    end
    return nothing
end

@inline function component_outputs!(y, ::MultibodyInterface, view, point, mode)
    y[view.outputs[1]] = internal(point, view, 1)
    return nothing
end
