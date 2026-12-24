# 작업 312u: Simscape Electrical RC Servo. 식은 PC 측정 docs/problems/312t-pc-probe.md 5절 (문서에는 식이 없다).

# Simscape는 kgf·cm를 9.81 N/kgf로 바꾼다 (9.80665가 아니다, PC 측정).
const EE_SERVO_KGF_CM_N_M = 9.81e-2

struct EEServoRecord
    rising_s::Float64
    high::Bool
    width_s::Float64
    direction::Int
    stop::Int
    start::Bool
end

"""
    RCServo(; rotation_range_deg=[0, 180], pulse_width_range_s=[550e-6, 2330e-6], threshold_V=3,
            initial_pulse_width_s=1.5e-3, nominal_voltage_V=4.8, stall_torque_N_m=2.4·0.0981,
            backdrive_torque_N_m=0.5·0.0981, time_60_deg_s=0.28, gear_ratio=320, rotor_inertia_kg_m2=1e-9,
            resolution_deg=0.1, measurement_error_deg=0, endstop_angles_deg=[-5, 185], endstop_stiffness_N_m_rad=1e6,
            endstop_damping_N_m_s_rad=0.01, signal_resistance_Ohm=18e3, initial_angle_deg=90, instrumented=false)

Simscape Electrical RC Servo다. 포트 (S, +, −, R, C): 신호, 전원 +, 전원 −, 축, 몸체. 상태는 축 각 θ (R − C, 처음 각 포함)와
각속도 ω다.

- 신호 v_S − v₋가 문턱을 올라가며 지나면 시각을 재고, 내려가며 지나면 폭 w를 정한다. 요구 각 θ_d는 w를 펄스 폭 범위에서
  회전 범위로 직선 보간한 값이다 (범위 밖은 끝 값). 첫 펄스 전에는 `initial_pulse_width_s`를 쓴다. 펄스가 끊기면 마지막
  값을 유지한다. 신호 전류 v_S/R_s.
- 제어: e = θ_d − (θ + 측정 오류). 꺼짐에서 |e| > 2·분해능이면 켜고, 켜짐에서 |e| < 분해능이면 끈다. 켜지면 모터에 전원
  전압을 e의 부호 d로 건다: i_m = (d v − k N ω)/R, 전원 전류 d i_m. 꺼지면 i_m = 0 (열린 회로).
- 모터: T_c = T_b/1.5, ω₀ = 60°/t₆₀, k = V₀ (1 − T_c/(T_st + T_c))/(ω₀ N), R = k V₀ N/(T_st + T_c). 인덕턴스는 없다.
- 축: (J_r N) dω/dt = N k i_m − 마찰 + τ + 끝 멈춤. 마찰 = √(2e) (T_b − T_c) exp(−(ω/ω_s)²) ω/ω_s + T_c tanh(ω/ω_c),
  ω_s = 0.1√2, ω_c = 0.01 rad/s. 끝 멈춤 (각이 범위 밖일 때만) −K (θ − θ_끝) − D ω.
- 회전자 관성에 N을 한 번만 곱한다 (Simscape, PC 측정). 실제 기어의 반사 관성 J_r N²을 원하면 `rotor_inertia_kg_m2`에
  N을 한 번 더 곱해 준다.

모드는 기록 (`memory`) 번호다. 기록은 (펄스 시작 시각, 신호 높음, 폭, 제어 방향 d ∈ {−1, 0, 1}, 끝 멈춤 ∈ {−1, 0, 1})이다.
`instrumented=true`이면 출력 (θ [deg], θ_d [deg], 펄스 폭 [ms])을 낸다. 고장 모드는 없다.
"""
struct RCServo <: Component
    angle_low_rad::Float64
    angle_high_rad::Float64
    width_low_s::Float64
    width_high_s::Float64
    threshold_V::Float64
    initial_width_s::Float64
    constant_N_m_A::Float64
    resistance_Ohm::Float64
    gear_ratio::Float64
    inertia_kg_m2::Float64
    backdrive_N_m::Float64
    coulomb_N_m::Float64
    resolution_rad::Float64
    error_rad::Float64
    stop_low_rad::Float64
    stop_high_rad::Float64
    stiffness_N_m_rad::Float64
    damping_N_m_s_rad::Float64
    signal_resistance_Ohm::Float64
    initial_angle_rad::Float64
    instrumented::Bool
    memory::Vector{EEServoRecord}
end

function ee_servo_pair(values, name)
    pair = Float64.(collect(values))
    if length(pair) != 2 || !all(isfinite, pair) || pair[2] <= pair[1]
        throw(ArgumentError("$name must be two increasing finite values"))
    end
    return pair
end

function RCServo(; rotation_range_deg=[0, 180], pulse_width_range_s=[550e-6, 2330e-6], threshold_V=3,
        initial_pulse_width_s=1.5e-3, nominal_voltage_V=4.8, stall_torque_N_m=2.4 * EE_SERVO_KGF_CM_N_M,
        backdrive_torque_N_m=0.5 * EE_SERVO_KGF_CM_N_M, time_60_deg_s=0.28, gear_ratio=320, rotor_inertia_kg_m2=1e-9,
        resolution_deg=0.1, measurement_error_deg=0, endstop_angles_deg=[-5, 185], endstop_stiffness_N_m_rad=1e6,
        endstop_damping_N_m_s_rad=0.01, signal_resistance_Ohm=18e3, initial_angle_deg=90, instrumented=false)
    angles = deg2rad.(ee_servo_pair(rotation_range_deg, :rotation_range_deg))
    widths = ee_servo_pair(pulse_width_range_s, :pulse_width_range_s)
    stops = deg2rad.(ee_servo_pair(endstop_angles_deg, :endstop_angles_deg))
    voltage_V = ee_positive_parameter(nominal_voltage_V, :nominal_voltage_V)
    stall = ee_positive_parameter(stall_torque_N_m, :stall_torque_N_m)
    backdrive = ee_nonnegative_parameter(backdrive_torque_N_m, :backdrive_torque_N_m)
    ratio = ee_positive_parameter(gear_ratio, :gear_ratio)
    coulomb = backdrive / 1.5
    no_load_rad_s = (pi / 3) / ee_positive_parameter(time_60_deg_s, :time_60_deg_s)
    constant = voltage_V * (1 - coulomb / (stall + coulomb)) / (no_load_rad_s * ratio)
    resistance = constant * voltage_V * ratio / (stall + coulomb)
    resolution = deg2rad(ee_positive_parameter(resolution_deg, :resolution_deg))
    return RCServo(angles[1], angles[2], widths[1], widths[2], finite_electrical_parameter(threshold_V, :threshold_V),
        ee_positive_parameter(initial_pulse_width_s, :initial_pulse_width_s), constant, resistance, ratio,
        ee_positive_parameter(rotor_inertia_kg_m2, :rotor_inertia_kg_m2) * ratio, backdrive, coulomb, resolution,
        deg2rad(finite_electrical_parameter(measurement_error_deg, :measurement_error_deg)), stops[1], stops[2],
        ee_nonnegative_parameter(endstop_stiffness_N_m_rad, :endstop_stiffness_N_m_rad),
        ee_nonnegative_parameter(endstop_damping_N_m_s_rad, :endstop_damping_N_m_s_rad),
        ee_positive_parameter(signal_resistance_Ohm, :signal_resistance_Ohm),
        deg2rad(finite_electrical_parameter(initial_angle_deg, :initial_angle_deg)), Bool(instrumented),
        [EEServoRecord(0.0, false, Float64(initial_pulse_width_s), 0, 0, true)])
end

port_domains(::RCServo) = (Electrical, Electrical, Electrical, MechanicalRotational, MechanicalRotational)
component_states(::RCServo) = 2
component_internals(::RCServo) = 1
momentum_states(::RCServo) = (2,)
initial_states(component::RCServo) = [component.initial_angle_rad, 0.0]
component_outputs(component::RCServo) = component.instrumented ? 3 : 0
is_linear(::RCServo) = false
component_guards(::RCServo) = 3
guard_directions(::RCServo) = (1, 1, 1)
crosses_from_rest(::RCServo) = true
initial_mode(::RCServo) = 1
settled_mode(::RCServo, view, point, mode) = mode

function ee_servo_demand_rad(component::RCServo, width_s)
    fraction = clamp((width_s - component.width_low_s) / (component.width_high_s - component.width_low_s), 0.0, 1.0)
    return component.angle_low_rad + fraction * (component.angle_high_rad - component.angle_low_rad)
end

ee_servo_error(component::RCServo, record, angle_rad) =
    ee_servo_demand_rad(component, record.width_s) - (angle_rad + component.error_rad)

ee_servo_signal_V(point, view) = across(point, view, 1) - across(point, view, 3)

@inline function guards!(values, component::RCServo, view, point, mode)
    record = component.memory[mode]
    if record.start
        values[view.guards[1]] = 1.0
        values[view.guards[2]] = -1.0
        values[view.guards[3]] = -1.0
        return nothing
    end
    margin = ee_servo_signal_V(point, view) - component.threshold_V
    values[view.guards[1]] = threshold_guard(margin, record.high)
    angle_rad = state(point, view, 1)
    error_rad = ee_servo_error(component, record, angle_rad)
    if record.direction == 0
        values[view.guards[2]] = abs(error_rad) - 2 * component.resolution_rad
    else
        values[view.guards[2]] = component.resolution_rad - record.direction * error_rad
    end
    if record.stop == 0
        values[view.guards[3]] = max(angle_rad - component.stop_high_rad, component.stop_low_rad - angle_rad)
    elseif record.stop > 0
        values[view.guards[3]] = component.stop_high_rad - angle_rad
    else
        values[view.guards[3]] = angle_rad - component.stop_low_rad
    end
    return nothing
end

function next_mode(component::RCServo, mode, guard, view, point)
    record = component.memory[mode]
    t = point.t
    angle_rad = state(point, view, 1)
    high = ee_servo_signal_V(point, view) > component.threshold_V
    rising_s = record.rising_s
    width_s = record.width_s
    if record.start
        # 시작에서 신호가 이미 높으면 t = 0을 펄스 시작으로 본다.
        rising_s = 0.0
    elseif guard == 1
        high = !record.high
        if high
            rising_s = t
        else
            width_s = t - record.rising_s
        end
    else
        high = record.high
    end
    error_rad = ee_servo_demand_rad(component, width_s) - (angle_rad + component.error_rad)
    direction = record.direction
    if record.start
        direction = abs(error_rad) > 2 * component.resolution_rad ? Int(sign(error_rad)) : 0
    elseif guard == 2
        direction = record.direction == 0 ? (error_rad >= 0 ? 1 : -1) : 0
    elseif direction == 0
        if abs(error_rad) > 2 * component.resolution_rad
            direction = Int(sign(error_rad))
        end
    elseif abs(error_rad) < component.resolution_rad
        direction = 0
    else
        direction = Int(sign(error_rad))
    end
    stop = record.stop
    if record.start
        stop = angle_rad > component.stop_high_rad ? 1 : (angle_rad < component.stop_low_rad ? -1 : 0)
    elseif guard == 3
        middle_rad = (component.stop_low_rad + component.stop_high_rad) / 2
        stop = record.stop == 0 ? (angle_rad > middle_rad ? 1 : -1) : 0
    end
    push!(component.memory, EEServoRecord(rising_s, high, width_s, direction, stop, false))
    return length(component.memory)
end

next_mode(component::RCServo, mode, guard) =
    throw(ArgumentError("RCServo needs the network point for its records"))

@inline function evaluate!(residual, jacobian, component::RCServo, view, point, mode)
    record = component.memory[mode]
    signal_A = ee_servo_signal_V(point, view) / component.signal_resistance_Ohm
    add_flow!(residual, view, 1, signal_A)
    add_flow!(residual, view, 3, -signal_A)
    stamp_conductance!(jacobian, view, 1, 3, 1 / component.signal_resistance_Ohm)
    if record.direction != 0
        speed_rad_s = state(point, view, 2)
        supply_V = across(point, view, 2) - across(point, view, 3)
        back_emf_V = component.constant_N_m_A * component.gear_ratio * speed_rad_s
        supply_A = (supply_V - record.direction * back_emf_V) / component.resistance_Ohm
        add_flow!(residual, view, 2, supply_A)
        add_flow!(residual, view, 3, -supply_A)
        stamp_conductance!(jacobian, view, 2, 3, 1 / component.resistance_Ohm)
    end
    return ee_stamp_rotor!(residual, jacobian, view, point, 5, 4, 1, 2)
end

function ee_servo_friction_N_m(component::RCServo, speed_rad_s)
    stribeck_rad_s = 0.1 * sqrt(2)
    ratio = speed_rad_s / stribeck_rad_s
    return sqrt(2 * exp(1)) * (component.backdrive_N_m - component.coulomb_N_m) * exp(-ratio^2) * ratio +
        component.coulomb_N_m * tanh(speed_rad_s / 0.01)
end

@inline function state_derivatives!(dx, component::RCServo, view, point, mode)
    record = component.memory[mode]
    angle_rad = state(point, view, 1)
    speed_rad_s = state(point, view, 2)
    motor_N_m = 0.0
    if record.direction != 0
        supply_V = across(point, view, 2) - across(point, view, 3)
        motor_A = (record.direction * supply_V - component.constant_N_m_A * component.gear_ratio * speed_rad_s) /
            component.resistance_Ohm
        motor_N_m = component.gear_ratio * component.constant_N_m_A * motor_A
    end
    stop_N_m = 0.0
    if record.stop > 0
        stop_N_m = -component.stiffness_N_m_rad * (angle_rad - component.stop_high_rad) -
            component.damping_N_m_s_rad * speed_rad_s
    elseif record.stop < 0
        stop_N_m = -component.stiffness_N_m_rad * (angle_rad - component.stop_low_rad) -
            component.damping_N_m_s_rad * speed_rad_s
    end
    dx[view.states[1]] = speed_rad_s
    dx[view.states[2]] = (motor_N_m - ee_servo_friction_N_m(component, speed_rad_s) + internal(point, view, 1) +
        stop_N_m) / component.inertia_kg_m2
    return nothing
end

@inline function component_outputs!(y, component::RCServo, view, point, mode)
    if component.instrumented
        record = component.memory[mode]
        y[view.outputs[1]] = rad2deg(state(point, view, 1))
        y[view.outputs[2]] = rad2deg(ee_servo_demand_rad(component, record.width_s))
        y[view.outputs[3]] = record.width_s * 1e3
    end
    return nothing
end
