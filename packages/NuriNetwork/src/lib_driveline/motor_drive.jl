# Driveline Motor & Drive (System Level): 토크 요구를 따르는 전동기와 구동기의 일률 균형 모델.
# 식은 MathWorks 공개 문서와 PC의 매개변수 표 (`.sscp`라 원본 식은 못 읽음)를 따른다.

"""
    MotorDrive(; maximum_torque_N_m=400, maximum_power_W=200e3, time_constant_s=0.02, efficiency=1,
               efficiency_speed_rpm=3750, efficiency_torque_N_m=100, speed_threshold_rad_s=1e-3)

Simscape Driveline Motor & Drive (System Level). 포트 (+, −, C 케이스, R 회전자), 입력 u₁은 토크 요구
τ_ref [N·m], 출력 y₁은 회전 속도 ω = ω_R − ω_C [rad/s]다. 상태는 지연 토크 요구 τ_d이고

    dτ_d/dt = (τ_ref − τ_d) / T_c
    τ = clamp(τ_d, −L, L),  L = min(τ_max, P_max / max(|ω|, ω_th))
    P_loss = k τ²,  k = ω_η (1 − η) / (τ_η η),  P_elec = ω τ + P_loss,  i = P_elec / (v₊ − v₋)

이다 (τ는 R을 양으로 돌리고 C가 반력을 받는다, i는 +로 들어가는 전류). 지연이 먼저, 포화가 나중이고 지연 상태는
포화하지 않는다 (MATLAB 탐침 2026-12-22: 0.33 s에서 τ_d = 410.9, τ = 400 N·m).
열 포트는 아직 없다.
"""
struct MotorDrive <: Component
    maximum_torque_N_m::Float64
    maximum_power_W::Float64
    time_constant_s::Float64
    loss_coefficient::Float64
    speed_threshold_rad_s::Float64

    function MotorDrive(; maximum_torque_N_m=400, maximum_power_W=200e3, time_constant_s=0.02, efficiency=1,
                        efficiency_speed_rpm=3750, efficiency_torque_N_m=100, speed_threshold_rad_s=1e-3)
        maximum_torque_N_m = checked_positive_parameter(maximum_torque_N_m, :maximum_torque_N_m)
        maximum_power_W = checked_positive_parameter(maximum_power_W, :maximum_power_W)
        time_constant_s = checked_positive_parameter(time_constant_s, :time_constant_s)
        efficiency = checked_positive_parameter(efficiency, :efficiency)
        if efficiency > 1
            throw(ArgumentError("efficiency must be in (0, 1]"))
        end
        speed_rad_s = checked_positive_parameter(efficiency_speed_rpm, :efficiency_speed_rpm) * pi / 30
        torque_N_m = checked_positive_parameter(efficiency_torque_N_m, :efficiency_torque_N_m)
        loss_coefficient = speed_rad_s * (1 - efficiency) / (torque_N_m * efficiency)
        speed_threshold_rad_s = checked_positive_parameter(speed_threshold_rad_s, :speed_threshold_rad_s)
        return new(maximum_torque_N_m, maximum_power_W, time_constant_s, loss_coefficient, speed_threshold_rad_s)
    end
end

port_domains(::MotorDrive) = (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
component_states(::MotorDrive) = 1
component_inputs(::MotorDrive) = 1
component_outputs(::MotorDrive) = 1
is_linear(::MotorDrive) = false
initial_states(::MotorDrive) = [0.0]

"""
    motor_torque_limit(motor, speed_rad_s)

속도 ω에서 토크 한계 min(τ_max, P_max / max(|ω|, ω_th)) [N·m]를 반환한다.
"""
@inline function motor_torque_limit(motor::MotorDrive, speed_rad_s)
    return min(motor.maximum_torque_N_m, motor.maximum_power_W / max(abs(speed_rad_s), motor.speed_threshold_rad_s))
end

"""
    motor_electric_torque(motor, lagged_torque_N_m, speed_rad_s)

지연 토크 τ_d를 한계 L(ω)로 자른 전기 토크 τ와 ∂τ/∂ω를 반환한다.
"""
@inline function motor_electric_torque(motor::MotorDrive, lagged_torque_N_m, speed_rad_s)
    limit = motor_torque_limit(motor, speed_rad_s)
    if abs(lagged_torque_N_m) <= limit
        return lagged_torque_N_m, 0.0
    end
    direction = lagged_torque_N_m > 0 ? 1.0 : -1.0
    # 일률 한계 구간에서 L = P_max / |ω|이므로 ∂L/∂ω = −L sign(ω) / |ω|.
    power_limited = motor.maximum_power_W / max(abs(speed_rad_s), motor.speed_threshold_rad_s) < motor.maximum_torque_N_m
    if power_limited && abs(speed_rad_s) > motor.speed_threshold_rad_s
        limit_slope = -limit * sign(speed_rad_s) / abs(speed_rad_s)
        return direction * limit, direction * limit_slope
    end
    return direction * limit, 0.0
end

@inline motor_speed(point, view) = across(point, view, 4) - across(point, view, 3)

@inline function evaluate!(residual, jacobian, motor::MotorDrive, view, point, mode)
    speed_rad_s = motor_speed(point, view)
    torque_N_m, torque_by_speed = motor_electric_torque(motor, state(point, view, 1), speed_rad_s)
    # 전압 0 (뉴턴 첫 추정)에서 나눗셈을 피하려고 |v| ≥ 1e-6 V로 자른다.
    raw_voltage_V = across(point, view, 1) - across(point, view, 2)
    voltage_V = raw_voltage_V < 0 ? min(raw_voltage_V, -1e-6) : max(raw_voltage_V, 1e-6)
    power_W = speed_rad_s * torque_N_m + motor.loss_coefficient * torque_N_m^2
    current_A = power_W / voltage_V
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    # R에 −τ (돌리는 토크), C에 +τ (반력).
    add_flow!(residual, view, 4, -torque_N_m)
    add_flow!(residual, view, 3, torque_N_m)
    plus = port_node(view, 1)
    minus = port_node(view, 2)
    case = port_node(view, 3)
    rotor = port_node(view, 4)
    by_voltage = abs(raw_voltage_V) >= 1e-6 ? -current_A / voltage_V : 0.0
    # ∂P/∂ω = τ + (ω + 2 k τ) ∂τ/∂ω (일률 한계에서 τ가 ω에 달린다).
    by_speed = (torque_N_m + (speed_rad_s + 2 * motor.loss_coefficient * torque_N_m) * torque_by_speed) / voltage_V
    add_jacobian!(jacobian, rotor, rotor, -torque_by_speed)
    add_jacobian!(jacobian, rotor, case, torque_by_speed)
    add_jacobian!(jacobian, case, rotor, torque_by_speed)
    add_jacobian!(jacobian, case, case, -torque_by_speed)
    for (row, sign) in ((plus, 1.0), (minus, -1.0))
        add_jacobian!(jacobian, row, plus, sign * by_voltage)
        add_jacobian!(jacobian, row, minus, -sign * by_voltage)
        add_jacobian!(jacobian, row, rotor, sign * by_speed)
        add_jacobian!(jacobian, row, case, -sign * by_speed)
    end
    return nothing
end

@inline function state_derivatives!(dx, motor::MotorDrive, view, point, mode)
    dx[view.states[1]] = (input(point, view, 1) - state(point, view, 1)) / motor.time_constant_s
    return nothing
end

@inline function component_outputs!(y, ::MotorDrive, view, point, mode)
    y[view.outputs[1]] = motor_speed(point, view)
    return nothing
end
