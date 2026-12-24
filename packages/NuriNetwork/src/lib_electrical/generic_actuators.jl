# 작업 313a: Simscape Electrical Generic Rotary Actuator, Generic Linear Actuator.
# 식은 PC 측정 docs/problems/312z-pc-probe.md 4절. 기본 토크-속도 표는 기록 ga_r_speed, ga_l_speed에서 읽었다
# (정격 전압의 T₀가 속도에 대해 직선이다).

const EE_ACTUATOR_RPM_RAD_S = pi / 30

"""
    EEGenericActuator

Generic Rotary Actuator와 Generic Linear Actuator의 공통 코어다. 포트 (+, −, R, C): 전기 +, 전기 −, 축 (이동자),
케이스. 아래는 회전형 기호이고 직선형은 T → F [N], ω → v [m/s], J → m [kg]이다. 상태는 축 속도 ω = ω_R − ω_C
하나다. 생성자는 `GenericRotaryActuator`, `GenericLinearActuator`이다.

- T₀(ω): 정격 전압 V_r의 토크-속도 표, 직선 보간, 범위 밖은 끝 구간 기울기로 늘린다. V = v₊ − v₋, s = sign(V).
- 전기 토크 T = s T₀(s ω) |V|/V_r. 축: J dω/dt = T − λ ω + τ (τ는 R 절점이 축에 주는 토크).
- 손실 계수 k = ((1/η − 1) T₁ ω₁ − P_b)/T₁², T₁ = T₀(ω₁). P₀ = s ω T₀(s ω) + k T₀(s ω)².
- 전류 (+에서 −로): 평균 방식 i = s (P₀ + P_b)/V_r. PWM 방식은 |V| > V_r/2이면 i = s P₀/V_r + P_b V/V_r²,
  아니면 i = P_b V/V_r². 문턱은 감시 함수 g = |V| − V_r/2 (양쪽 방향)의 모드 사건이다 (모드 0: 위, 1: 아래).
"""
struct EEGenericActuator <: Component
    linear::Bool
    rated_voltage_V::Float64
    speeds::Vector{Float64}
    torques::Vector{Float64}
    loss_coefficient::Float64
    base_power_W::Float64
    inertia::Float64
    damping::Float64
    pwm::Bool
    initial_speed::Float64
end

function ee_actuator_table(speeds, torques, speed_name, torque_name)
    points = Float64.(collect(speeds))
    values = Float64.(collect(torques))
    if length(points) < 2 || length(points) != length(values)
        throw(ArgumentError("$speed_name and $torque_name must have the same length of at least 2"))
    end
    if !all(isfinite, points) || !all(isfinite, values)
        throw(ArgumentError("$speed_name and $torque_name must be finite"))
    end
    if any(diff(points) .<= 0)
        throw(ArgumentError("$speed_name must be strictly increasing"))
    end
    return points, values
end

function EEGenericActuator(linear, rated_voltage_V, speeds, torques, efficiency_percent, efficiency_speed,
        base_power_W, inertia, damping, current_model, initial_speed, names)
    if current_model ∉ (:pwm, :average)
        throw(ArgumentError("current_model must be :pwm or :average"))
    end
    voltage_V = ee_positive_parameter(rated_voltage_V, :rated_voltage_V)
    points, values = ee_actuator_table(speeds, torques, names.speeds, names.torques)
    efficiency = ee_positive_parameter(efficiency_percent, :efficiency_percent) / 100
    if efficiency >= 1
        throw(ArgumentError("efficiency_percent must be less than 100"))
    end
    rated_speed = finite_electrical_parameter(efficiency_speed, names.efficiency_speed)
    base_W = ee_nonnegative_parameter(base_power_W, :base_power_W)
    # 효율을 준 점의 토크 T₁ = T₀(ω₁)와 손실 계수 k.
    rated_torque = ee_table_value(points, values, rated_speed, :linear)[1]
    if rated_torque == 0
        throw(ArgumentError("torque table must be nonzero at the efficiency speed"))
    end
    coefficient = ((1 / efficiency - 1) * rated_torque * rated_speed - base_W) / rated_torque^2
    if coefficient <= 0
        throw(ArgumentError("loss coefficient must be positive (check efficiency and base power)"))
    end
    return EEGenericActuator(linear, voltage_V, points, values, coefficient, base_W,
        ee_positive_parameter(inertia, names.inertia), ee_nonnegative_parameter(damping, names.damping),
        current_model === :pwm, finite_electrical_parameter(initial_speed, names.initial_speed))
end

"""
    GenericRotaryActuator(; rated_voltage_V=12, speeds_rad_s=[0, 2500·π/30], torques_N_m=[0.025, 0],
        efficiency_percent=80, efficiency_speed_rad_s=2000·π/30, base_power_W=0.1, inertia_kg_m2=1e-4,
        damping_N_m_s_rad=1e-8, current_model=:pwm, initial_speed_rad_s=0)

Simscape Electrical Generic Rotary Actuator다. 포트 (+, −, R, C). 정격 전압의 토크-속도 표 T₀(ω)로

    T = sign(V) T₀(sign(V) ω) |V|/V_r,   J dω/dt = T − λ ω + τ

를 푼다. 손실 계수 k = ((1/η − 1) T₁ ω₁ − P_b)/T₁², T₁ = T₀(ω₁)다. 전류 식과 PWM 문턱 (V_r/2)은
`EEGenericActuator`에 있다. `current_model`은 `:pwm` (기본) 또는 `:average`다. 열 포트는 없다.
"""
function GenericRotaryActuator(; rated_voltage_V=12, speeds_rad_s=[0, 2500 * EE_ACTUATOR_RPM_RAD_S],
        torques_N_m=[0.025, 0], efficiency_percent=80, efficiency_speed_rad_s=2000 * EE_ACTUATOR_RPM_RAD_S,
        base_power_W=0.1, inertia_kg_m2=1e-4, damping_N_m_s_rad=1e-8, current_model=:pwm, initial_speed_rad_s=0)
    names = (; speeds=:speeds_rad_s, torques=:torques_N_m, efficiency_speed=:efficiency_speed_rad_s,
        inertia=:inertia_kg_m2, damping=:damping_N_m_s_rad, initial_speed=:initial_speed_rad_s)
    return EEGenericActuator(false, rated_voltage_V, speeds_rad_s, torques_N_m, efficiency_percent,
        efficiency_speed_rad_s, base_power_W, inertia_kg_m2, damping_N_m_s_rad, current_model, initial_speed_rad_s,
        names)
end

"""
    GenericLinearActuator(; rated_voltage_V=12, speeds_m_s=[0, 25], forces_N=[2.5, 0], efficiency_percent=70,
        efficiency_speed_m_s=20, base_power_W=2, mass_kg=0.1, damping_N_s_m=1e-5, current_model=:pwm,
        initial_speed_m_s=0)

Simscape Electrical Generic Linear Actuator다. 포트 (+, −, R, C). 정격 전압의 힘-속도 표 F₀(v)로

    F = sign(V) F₀(sign(V) v) |V|/V_r,   m dv/dt = F − λ v + f

를 푼다 (f는 R 절점이 이동자에 주는 힘). 손실과 전류 식은 회전형과 같다 (`EEGenericActuator`).
"""
function GenericLinearActuator(; rated_voltage_V=12, speeds_m_s=[0, 25], forces_N=[2.5, 0], efficiency_percent=70,
        efficiency_speed_m_s=20, base_power_W=2, mass_kg=0.1, damping_N_s_m=1e-5, current_model=:pwm,
        initial_speed_m_s=0)
    names = (; speeds=:speeds_m_s, torques=:forces_N, efficiency_speed=:efficiency_speed_m_s, inertia=:mass_kg,
        damping=:damping_N_s_m, initial_speed=:initial_speed_m_s)
    return EEGenericActuator(true, rated_voltage_V, speeds_m_s, forces_N, efficiency_percent, efficiency_speed_m_s,
        base_power_W, mass_kg, damping_N_s_m, current_model, initial_speed_m_s, names)
end

function port_domains(component::EEGenericActuator)
    if component.linear
        return (Electrical, Electrical, MechanicalTranslational, MechanicalTranslational)
    end
    return (Electrical, Electrical, MechanicalRotational, MechanicalRotational)
end
component_states(::EEGenericActuator) = 1
component_internals(::EEGenericActuator) = 1
momentum_states(::EEGenericActuator) = (1,)
initial_states(component::EEGenericActuator) = [component.initial_speed]
is_linear(::EEGenericActuator) = false
component_guards(component::EEGenericActuator) = component.pwm ? 1 : 0
guard_directions(component::EEGenericActuator) = component.pwm ? (0,) : ()
next_mode(::EEGenericActuator, mode, guard) = 1 - mode

ee_actuator_voltage_V(point, view) = across(point, view, 1) - across(point, view, 2)

# PWM 문턱 감시 함수 g = |V| − V_r/2. 음수 (또는 0)이면 모드 1 (아래)이다.
ee_actuator_guard(component::EEGenericActuator, voltage_V) = abs(voltage_V) - component.rated_voltage_V / 2

function settled_mode(component::EEGenericActuator, view, point, mode)
    if !component.pwm
        return 0
    end
    return ee_actuator_guard(component, ee_actuator_voltage_V(point, view)) <= 0 ? 1 : 0
end

@inline function guards!(values, component::EEGenericActuator, view, point, mode)
    if component.pwm
        values[view.guards[1]] = ee_actuator_guard(component, ee_actuator_voltage_V(point, view))
    end
    return nothing
end

"""
    generic_actuator_torque(component, voltage_V, speed)

전기 토크 (직선형은 힘) T = s T₀(s ω) |V|/V_r와 정격 전압의 P₀ = s ω T₀(s ω) + k T₀(s ω)² [W]를 돌려준다.
s = sign(V)다.
"""
function generic_actuator_torque(component::EEGenericActuator, voltage_V, speed)
    direction = sign(voltage_V)
    rated_torque = ee_table_value(component.speeds, component.torques, direction * speed, :linear)[1]
    torque = direction * rated_torque * abs(voltage_V) / component.rated_voltage_V
    power_W = direction * speed * rated_torque + component.loss_coefficient * rated_torque^2
    return torque, power_W
end

"""
    generic_actuator_current(component, voltage_V, speed, mode)

+ 단자로 들어가는 전류 i [A]와 ∂i/∂V [S]를 돌려준다. 평균 방식 i = s (P₀ + P_b)/V_r, PWM 방식 모드 0은
i = s P₀/V_r + P_b V/V_r², 모드 1은 i = P_b V/V_r²다.
"""
function generic_actuator_current(component::EEGenericActuator, voltage_V, speed, mode)
    direction = sign(voltage_V)
    rated_V = component.rated_voltage_V
    power_W = generic_actuator_torque(component, voltage_V, speed)[2]
    if !component.pwm
        return direction * (power_W + component.base_power_W) / rated_V, 0.0
    end
    # PWM: 바탕 전력 P_b는 전압에 비례하는 전도도 P_b/V_r²로 흐른다.
    conductance_S = component.base_power_W / rated_V^2
    if mode == 0
        return direction * power_W / rated_V + conductance_S * voltage_V, conductance_S
    end
    return conductance_S * voltage_V, conductance_S
end

@inline function evaluate!(residual, jacobian, component::EEGenericActuator, view, point, mode)
    voltage_V = ee_actuator_voltage_V(point, view)
    current_A, conductance_S = generic_actuator_current(component, voltage_V, state(point, view, 1), mode)
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    stamp_conductance!(jacobian, view, 1, 2, conductance_S)
    return ee_stamp_rotor!(residual, jacobian, view, point, 4, 3, 1, 1)
end

@inline function state_derivatives!(dx, component::EEGenericActuator, view, point, mode)
    speed = state(point, view, 1)
    torque = generic_actuator_torque(component, ee_actuator_voltage_V(point, view), speed)[1]
    dx[view.states[1]] = (torque - component.damping * speed + internal(point, view, 1)) / component.inertia
    return nothing
end
