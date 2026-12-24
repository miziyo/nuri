# 작업 313a: Simscape Electrical Piezo Rotary Actuator, Piezo Linear Actuator.
# 식은 PC 측정 docs/problems/312z-pc-probe.md 5절. 공진 파형은 풀지 않는 실효값 정상 상태 모델이다.

"""
    EEPiezoActuator

Piezo Rotary Actuator와 Piezo Linear Actuator의 공통 코어다. 포트 (R, C): 이동자 (축), 케이스. 입력은 구동 주파수
f [Hz]와 전압 실효값 V [V] (이 순서), 출력은 전류 실효값 i [A]와 이동자 속도 v = v_R − v_C다. 상태는 v 하나, 내부
변수는 R 절점이 이동자에 주는 힘 (토크) τ다. 아래는 직선형 기호이고 회전형은 F → T, v → ω다.

- x = Q (f/f₀ − f₀/f), H = 1/√(1 + x²) (= cos φ), sin φ = x H. s = sign(V), u = |V|/V_r, y = s v.
- b = (F_m (1 − v_r/v_m) − F_r)/(v_r (v_r − v_m)), a = F_m/v_m − b v_m.
- 구동 (모드 0, V ≠ 0): F_e = H (F_m u − a y), F = s clip(F_e − b y |y|, ±H F_m u).
  i_m = F_e F_m/(2 V_r a), i = √((i_m cos φ)² + (2π f C_p |V| − i_m sin φ)²).
- 전압이 정확히 0 (모드 1): 구동력과 전류는 0이고 마찰만 걸린다.
  F = −(sign(v) (F_C + (F_H − F_C) e^(−k_t |v|)) + B v), |v| < v_th이면 원점에서 v_th의 값까지 직선이다.
- 이동자: m dv/dt = F + τ.

모드는 시작과 사건 뒤의 모드 정리에서 V = 0인지로 정한다 (`settled_mode`). 감시 함수는 늘 양수다 (V가 연속으로
0을 지나는 순간은 한 점이라 모드를 바꾸지 않는다). f ≤ 0이면 오류다 (Simscape도 멈춘다).
"""
struct EEPiezoActuator <: Component
    linear::Bool
    resonance_Hz::Float64
    rated_voltage_V::Float64
    max_force::Float64
    quality_factor::Float64
    capacitance_F::Float64
    inertia::Float64
    holding_force::Float64
    coulomb_force::Float64
    viscous::Float64
    stribeck_coefficient::Float64
    threshold_speed::Float64
    initial_speed::Float64
    linear_coefficient::Float64
    quadratic_coefficient::Float64
end

function EEPiezoActuator(linear, resonance_Hz, rated_voltage_V, rated_force, rated_speed, max_speed, max_force,
        quality_factor, capacitance_F, inertia, holding_force, coulomb_force, viscous, stribeck, threshold_speed,
        initial_speed, names)
    force_r = ee_positive_parameter(rated_force, names.rated_force)
    force_m = ee_positive_parameter(max_force, names.max_force)
    speed_r = ee_positive_parameter(rated_speed, names.rated_speed)
    speed_m = ee_positive_parameter(max_speed, names.max_speed)
    if speed_r >= speed_m
        throw(ArgumentError("$(names.rated_speed) must be less than $(names.max_speed)"))
    end
    # 힘-속도 곡선 F = F_m − a v − b v²이 (v_r, F_r)과 (v_m, 0)을 지난다.
    quadratic = (force_m * (1 - speed_r / speed_m) - force_r) / (speed_r * (speed_r - speed_m))
    slope = force_m / speed_m - quadratic * speed_m
    if slope <= 0
        throw(ArgumentError("rated and maximum force and speed give a nonpositive force-speed slope"))
    end
    holding = ee_nonnegative_parameter(holding_force, names.holding_force)
    coulomb = ee_nonnegative_parameter(coulomb_force, names.coulomb_force)
    return EEPiezoActuator(linear, ee_positive_parameter(resonance_Hz, :resonance_frequency_Hz),
        ee_positive_parameter(rated_voltage_V, :rated_voltage_V), force_m,
        ee_positive_parameter(quality_factor, :quality_factor), ee_positive_parameter(capacitance_F, :capacitance_F),
        ee_positive_parameter(inertia, names.inertia), holding, coulomb, ee_nonnegative_parameter(viscous, names.viscous),
        ee_nonnegative_parameter(stribeck, names.stribeck), ee_positive_parameter(threshold_speed, names.threshold_speed),
        finite_electrical_parameter(initial_speed, names.initial_speed), slope, quadratic)
end

"""
    PiezoLinearActuator(; resonance_frequency_Hz=92e3, rated_voltage_V=5.7, rated_force_N=0.1, rated_speed_m_s=0.05,
        max_speed_m_s=0.15, max_force_N=0.15, quality_factor=100, capacitance_F=5e-9, mass_kg=0.3e-3,
        holding_force_N=0.3, coulomb_force_N=0.15, viscous_N_s_m=0.01, stribeck_s_m=100, threshold_speed_m_s=1e-4,
        initial_speed_m_s=0)

Simscape Electrical Piezo Linear Actuator다. 포트 (R, C), 입력 (f [Hz], V 실효값 [V]), 출력 (i 실효값 [A], v [m/s]).
식은 `EEPiezoActuator`에 있다:

    F = s clip(H (F_m u − a y) − b y |y|, ±H F_m u),   m dv/dt = F + τ

기본값은 b = 0이라 힘-속도 곡선이 직선이다.
"""
function PiezoLinearActuator(; resonance_frequency_Hz=92e3, rated_voltage_V=5.7, rated_force_N=0.1,
        rated_speed_m_s=0.05, max_speed_m_s=0.15, max_force_N=0.15, quality_factor=100, capacitance_F=5e-9,
        mass_kg=0.3e-3, holding_force_N=0.3, coulomb_force_N=0.15, viscous_N_s_m=0.01, stribeck_s_m=100,
        threshold_speed_m_s=1e-4, initial_speed_m_s=0)
    names = (; rated_force=:rated_force_N, max_force=:max_force_N, rated_speed=:rated_speed_m_s,
        max_speed=:max_speed_m_s, inertia=:mass_kg, holding_force=:holding_force_N, coulomb_force=:coulomb_force_N,
        viscous=:viscous_N_s_m, stribeck=:stribeck_s_m, threshold_speed=:threshold_speed_m_s,
        initial_speed=:initial_speed_m_s)
    return EEPiezoActuator(true, resonance_frequency_Hz, rated_voltage_V, rated_force_N, rated_speed_m_s,
        max_speed_m_s, max_force_N, quality_factor, capacitance_F, mass_kg, holding_force_N, coulomb_force_N,
        viscous_N_s_m, stribeck_s_m, threshold_speed_m_s, initial_speed_m_s, names)
end

"""
    PiezoRotaryActuator(; resonance_frequency_Hz=40e3, rated_voltage_V=130, rated_torque_N_m=0.5,
        rated_speed_rad_s=100·π/30, max_speed_rad_s=160·π/30, max_torque_N_m=1, quality_factor=100, capacitance_F=5e-9,
        inertia_kg_m2=2e-5, holding_torque_N_m=1.5, coulomb_torque_N_m=1, viscous_N_m_s_rad=1e-3, stribeck_s_rad=10,
        threshold_speed_rad_s=1e-4, initial_speed_rad_s=0)

Simscape Electrical Piezo Rotary Actuator다. 포트 (R, C), 입력 (f [Hz], V 실효값 [V]), 출력 (i 실효값 [A], ω [rad/s]).
식은 `EEPiezoActuator`에서 F → T, v → ω로 바꾼 것이다:

    T = s clip(H (T_m u − a y) − b y |y|, ±H T_m u),   J dω/dt = T + τ
"""
function PiezoRotaryActuator(; resonance_frequency_Hz=40e3, rated_voltage_V=130, rated_torque_N_m=0.5,
        rated_speed_rad_s=100 * EE_ACTUATOR_RPM_RAD_S, max_speed_rad_s=160 * EE_ACTUATOR_RPM_RAD_S, max_torque_N_m=1,
        quality_factor=100, capacitance_F=5e-9, inertia_kg_m2=2e-5, holding_torque_N_m=1.5, coulomb_torque_N_m=1,
        viscous_N_m_s_rad=1e-3, stribeck_s_rad=10, threshold_speed_rad_s=1e-4, initial_speed_rad_s=0)
    names = (; rated_force=:rated_torque_N_m, max_force=:max_torque_N_m, rated_speed=:rated_speed_rad_s,
        max_speed=:max_speed_rad_s, inertia=:inertia_kg_m2, holding_force=:holding_torque_N_m,
        coulomb_force=:coulomb_torque_N_m, viscous=:viscous_N_m_s_rad, stribeck=:stribeck_s_rad,
        threshold_speed=:threshold_speed_rad_s, initial_speed=:initial_speed_rad_s)
    return EEPiezoActuator(false, resonance_frequency_Hz, rated_voltage_V, rated_torque_N_m, rated_speed_rad_s,
        max_speed_rad_s, max_torque_N_m, quality_factor, capacitance_F, inertia_kg_m2, holding_torque_N_m,
        coulomb_torque_N_m, viscous_N_m_s_rad, stribeck_s_rad, threshold_speed_rad_s, initial_speed_rad_s, names)
end

function port_domains(component::EEPiezoActuator)
    if component.linear
        return (MechanicalTranslational, MechanicalTranslational)
    end
    return (MechanicalRotational, MechanicalRotational)
end
component_inputs(::EEPiezoActuator) = 2
component_outputs(::EEPiezoActuator) = 2
component_states(::EEPiezoActuator) = 1
component_internals(::EEPiezoActuator) = 1
momentum_states(::EEPiezoActuator) = (1,)
initial_states(component::EEPiezoActuator) = [component.initial_speed]
is_linear(::EEPiezoActuator) = false
component_guards(::EEPiezoActuator) = 1
guard_directions(::EEPiezoActuator) = (0,)
next_mode(::EEPiezoActuator, mode, guard) = mode

# 모드 1은 전압 입력이 정확히 0인 경우 (마찰만)다.
settled_mode(::EEPiezoActuator, view, point, mode) = input(point, view, 2) == 0 ? 1 : 0

@inline function guards!(values, ::EEPiezoActuator, view, point, mode)
    values[view.guards[1]] = 1.0
    return nothing
end

"""
    piezo_friction(component, speed)

V = 0일 때 이동자의 움직임을 막는 마찰 sign(v) (F_C + (F_H − F_C) e^(−k_t |v|)) + B v다. |v| < v_th이면
v/v_th 곱하기 v_th의 값이다.
"""
function piezo_friction(component::EEPiezoActuator, speed)
    magnitude = max(abs(speed), component.threshold_speed)
    drop = component.holding_force - component.coulomb_force
    friction = component.coulomb_force + drop * exp(-component.stribeck_coefficient * magnitude) +
        component.viscous * magnitude
    if abs(speed) < component.threshold_speed
        return friction * speed / component.threshold_speed
    end
    return sign(speed) * friction
end

"""
    piezo_drive(component, frequency_Hz, voltage_V, speed)

전압이 0이 아닐 때의 구동력 F와 전류 실효값 i [A]를 돌려준다 (식은 `EEPiezoActuator`).
"""
function piezo_drive(component::EEPiezoActuator, frequency_Hz, voltage_V, speed)
    if frequency_Hz <= 0
        throw(ArgumentError("piezo drive frequency must be positive"))
    end
    resonance = component.resonance_Hz
    detuning = component.quality_factor * (frequency_Hz / resonance - resonance / frequency_Hz)
    gain = 1 / sqrt(1 + detuning^2)
    direction = sign(voltage_V)
    level = abs(voltage_V) / component.rated_voltage_V
    relative_speed = direction * speed
    # 구동 가지: F_e = H (F_m u − a y), 자르기 한계 H F_m u.
    effective = gain * (component.max_force * level - component.linear_coefficient * relative_speed)
    limit = gain * component.max_force * level
    force = direction * clamp(effective - component.quadratic_coefficient * relative_speed * abs(relative_speed),
        -limit, limit)
    # 공진 가지의 전류 i_m과 정전 용량 전류 2π f C_p |V|.
    motional_A = effective * component.max_force / (2 * component.rated_voltage_V * component.linear_coefficient)
    capacitive_A = 2pi * frequency_Hz * component.capacitance_F * abs(voltage_V)
    current_A = sqrt((motional_A * gain)^2 + (capacitive_A - motional_A * detuning * gain)^2)
    return force, current_A
end

# 모드에 따른 (작동 힘, 전류 실효값).
function ee_piezo_force(component::EEPiezoActuator, view, point, mode)
    speed = state(point, view, 1)
    if mode == 1
        return -piezo_friction(component, speed), 0.0
    end
    return piezo_drive(component, input(point, view, 1), input(point, view, 2), speed)
end

@inline function evaluate!(residual, jacobian, component::EEPiezoActuator, view, point, mode)
    return ee_stamp_rotor!(residual, jacobian, view, point, 2, 1, 1, 1)
end

@inline function state_derivatives!(dx, component::EEPiezoActuator, view, point, mode)
    force = ee_piezo_force(component, view, point, mode)[1]
    dx[view.states[1]] = (force + internal(point, view, 1)) / component.inertia
    return nothing
end

@inline function component_outputs!(y, component::EEPiezoActuator, view, point, mode)
    y[view.outputs[1]] = ee_piezo_force(component, view, point, mode)[2]
    y[view.outputs[2]] = state(point, view, 1)
    return nothing
end
