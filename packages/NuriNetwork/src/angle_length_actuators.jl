# 상대 각과 길이를 입력 신호로 정하는 각도·위치 기반 구동기를 정의한다.
#
# 구동기 식 s_F − s_B = S(t)를 지키려면 입력 S의 시간 미분이 필요하다.
# Nuri의 입력 신호는 미분을 주지 않으므로, 구동기 안에 Simscape Simulink-PS Converter의
# "Filter input, derivatives calculated" (2차)와 같은 필터 1/(τ s + 1)²을 둔다.
# 필터 출력 f와 그 미분 f'은 상태이므로 상대 속도 제약 v_F − v_B = f'은 상태로 정해진다.

function actuator_filter_time_constant(value)
    time_constant_s = finite_mechanical_parameter(value, :filter_time_constant_s)
    if time_constant_s <= 0
        throw(ArgumentError("filter_time_constant_s must be positive"))
    end
    return time_constant_s
end

"""
    RelativeAngleActuatorAB(; filter_time_constant_s=0.001, initial_angle_rad=0)

입력 S [rad]를 필터 1/(τ s + 1)²에 통과시킨 f로 상대 각 θ_rel = θ_F − θ_B = f를 정한다.
필터 식은 τ² f'' + 2τ f' + f = S이고 τ는 filter_time_constant_s [s]다.
망에는 상대 각속도 제약 ω_F − ω_B = f' [rad/s]로 넣고, B에서 F로 흐르는 토크 [N·m]는 망에서 구한다.

시작 상대 각은 initial_angle_rad [rad]로 변위 연결 (B, F, initial_angle_rad)을 만든다.
nothing이면 연결을 만들지 않고 다른 연결로 정해진 상대 각을 쓴다.
필터 상태는 f(0) = θ_rel(0), f'(0) = 0에서 시작한다. Simscape는 f(0) = S(0)이므로,
같은 결과를 얻으려면 initial_angle_rad를 S(0)으로 준다.
"""
struct RelativeAngleActuatorAB <: Component
    filter_time_constant_s::Float64
    initial_angle_rad::Union{Nothing, Float64}

    function RelativeAngleActuatorAB(; filter_time_constant_s=0.001, initial_angle_rad=0)
        filter_time_constant_s = actuator_filter_time_constant(filter_time_constant_s)
        if initial_angle_rad !== nothing
            initial_angle_rad = ab_rotational_parameter(initial_angle_rad, :initial_angle_rad)
        end
        return new(filter_time_constant_s, initial_angle_rad)
    end
end

"""
    LengthActuatorPB(; filter_time_constant_s=0.001, initial_length_m=0)

입력 S [m]를 필터 1/(τ s + 1)²에 통과시킨 f로 길이 L = x_F − x_B = f를 정한다.
필터 식은 τ² f'' + 2τ f' + f = S이고 τ는 filter_time_constant_s [s]다.
망에는 상대 속도 제약 v_F − v_B = f' [m/s]로 넣고, B에서 F로 흐르는 힘 [N]은 망에서 구한다.

시작 길이는 initial_length_m [m]로 변위 연결 (B, F, initial_length_m)을 만든다.
nothing이면 연결을 만들지 않고 다른 연결로 정해진 길이를 쓴다.
필터 상태는 f(0) = L(0), f'(0) = 0에서 시작한다. Simscape는 f(0) = S(0)이므로,
같은 결과를 얻으려면 initial_length_m을 S(0)으로 준다.
"""
struct LengthActuatorPB <: Component
    filter_time_constant_s::Float64
    initial_length_m::Union{Nothing, Float64}

    function LengthActuatorPB(; filter_time_constant_s=0.001, initial_length_m=0)
        filter_time_constant_s = actuator_filter_time_constant(filter_time_constant_s)
        initial_length_m = pb_initial_length(initial_length_m)
        return new(filter_time_constant_s, initial_length_m)
    end
end

const DisplacementActuator = Union{RelativeAngleActuatorAB, LengthActuatorPB}

port_domains(::RelativeAngleActuatorAB) = (MechanicalRotationalAB, MechanicalRotationalAB)
port_domains(::LengthActuatorPB) = (MechanicalTranslationalPB, MechanicalTranslationalPB)
component_states(::DisplacementActuator) = 2
component_internals(::DisplacementActuator) = 1
component_inputs(::DisplacementActuator) = 1
initial_displacement_links(component::RelativeAngleActuatorAB) = ab_angle_link(component.initial_angle_rad)
initial_displacement_links(component::LengthActuatorPB) = pb_length_link(component.initial_length_m)

function initial_states(::DisplacementActuator, port_displacements)
    # 필터는 망의 시작 상대 변위에서 정지 상태로 시작한다.
    filtered_start = port_displacements[2] - port_displacements[1]
    filtered_rate_start = 0.0
    return [filtered_start, filtered_rate_start]
end

@inline function evaluate!(residual, jacobian, ::DisplacementActuator, view, point, mode)
    # evaluate_across_source!는 v_B − v_F = 값을 쓰므로 v_F − v_B = f'에는 −f'을 준다.
    filtered_rate = state(point, view, 2)
    return evaluate_across_source!(residual, jacobian, view, point, -filtered_rate)
end

@inline function state_derivatives!(dx, component::DisplacementActuator, view, point, mode)
    time_constant_s = component.filter_time_constant_s
    filtered = state(point, view, 1)
    filtered_rate = state(point, view, 2)
    command = input(point, view, 1)
    # τ² f'' + 2τ f' + f = S
    filtered_acceleration = (command - filtered - 2 * time_constant_s * filtered_rate) / time_constant_s^2
    dx[view.states[1]] = filtered_rate
    dx[view.states[2]] = filtered_acceleration
    return nothing
end
