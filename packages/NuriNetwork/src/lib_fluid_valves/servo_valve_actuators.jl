# Valve Actuator (H), Proportional and Servo-Valve Actuator (H): 포트 없는 신호 작동기.
# 식은 Simscape R2026a 수치로 확인했다 (docs/reports/409-hydraulic-valve-extras.md).

"""
    ValveActuatorH(; actuator_gain_m=5e-4, time_constant_s=0.01, valve_stroke_m=0.005, initial_position_m=0)

Valve Actuator (H). `ProportionalValveActuator`와 같은 식이다 (포화가 지연 앞에 있다):

    dx/dt = (clamp(K u, −x_s, x_s) − x)/τ
"""
ValveActuatorH(; keywords...) = ProportionalValveActuator(; keywords...)

"""
    ProportionalServoValveActuatorH(; gain=377, time_constant_s=0.002, saturation=0.3, initial_output=0)

Proportional and Servo-Valve Actuator (H). 입력 u, 출력 y (같은 단위)의 2차 폐루프:

    τ d²y/dt² + dy/dt = K clamp(u − y, −e_s, e_s),  y(0) = y₀, dy/dt(0) = 0

상태는 (y, v = dy/dt)다. 오차가 ±e_s 안이면 선형 (ω_n = √(K/τ), ζ = 1/(2 √(K τ)))이고, 밖이면 속도가 K e_s로
제한된다. 검사: K, τ, e_s > 0.
"""
struct ProportionalServoValveActuatorH <: Component
    gain::Float64
    time_constant_s::Float64
    saturation::Float64
    initial_output::Float64
end

function ProportionalServoValveActuatorH(; gain=377, time_constant_s=0.002, saturation=0.3, initial_output=0)
    gain = positive_valve_parameter(gain, :gain)
    time_constant_s = positive_valve_parameter(time_constant_s, :time_constant_s)
    saturation = positive_valve_parameter(saturation, :saturation)
    initial_output = valve_parameter(initial_output, :initial_output)
    return ProportionalServoValveActuatorH(gain, time_constant_s, saturation, initial_output)
end

port_domains(::ProportionalServoValveActuatorH) = ()
component_inputs(::ProportionalServoValveActuatorH) = 1
component_states(::ProportionalServoValveActuatorH) = 2
component_outputs(::ProportionalServoValveActuatorH) = 1
initial_states(component::ProportionalServoValveActuatorH) = [component.initial_output, 0.0]

@inline evaluate!(residual, jacobian, ::ProportionalServoValveActuatorH, view, point, mode) = nothing

@inline function state_derivatives!(dx, component::ProportionalServoValveActuatorH, view, point, mode)
    output = state(point, view, 1)
    rate = state(point, view, 2)
    error = input(point, view, 1) - output
    limited_error = min(max(error, -component.saturation), component.saturation)
    dx[view.states[1]] = rate
    dx[view.states[2]] = (component.gain * limited_error - rate) / component.time_constant_s
    return nothing
end

@inline function component_outputs!(y, component::ProportionalServoValveActuatorH, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end
