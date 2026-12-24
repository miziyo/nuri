# 작업 312r: Stepper Motor Driver와 Unipolar Stepper Motor Driver (ee_lib/Electromechanical/Reluctance & Stepper).
#
# 식 출처: MathWorks 문서 (steppermotordriver, 매개변수 기본값)와 PC Simscape 측정 (docs/problems/312r-pc-probe.md 2·3절,
# 블록 원본은 열지 않음).

abstract type EEStepperDriver <: Component end

# 걸음 순서표의 (A 부호, B 부호). Full은 4걸음, Half는 8걸음이다 (0번이 시각 0의 상태).
const EE_FULL_STEP_SIGNS = ((1, -1), (1, 1), (-1, 1), (-1, -1))
const EE_HALF_STEP_SIGNS = ((1, -1), (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1))

function ee_stepper_symbol(value, choices, name)
    if value ∉ choices
        throw(ArgumentError("$(name) must be one of $(choices)"))
    end
    return value
end

"""
    StepperMotorDriver(; simulation=:stepping, stepping_mode=:full, enable_threshold_V=2.5, reverse_threshold_V=2.5,
        output_voltage_V=10, supply_voltage_V=10, microsteps=4, maximum_current_A=1.2,
        step_rate_sensitivity_Hz_V=10, power_supply=:internal)

Stepper Motor Driver다. 포트 (ENA, REF, REV, A+, A−, B+, B−[, VM, GND]). 논리 포트는 전류가 없다.
V_A = v(A+) − v(A−), V_B = v(B+) − v(B−)는 이상 전압원이고 내부 미지수는 A+, B+에서 나가는 전류 i_A, i_B다.

- 걸음: v_ENA − v_REF가 문턱을 올라가며 지날 때 한 걸음 간다. 그때 v_REV − v_REF가 문턱보다 크면 거꾸로 간다.
  시각 0은 0번 상태이고 처음부터 높은 ENA는 걸음으로 세지 않는다.
- `:full`, `:half`: V_A, V_B = (부호) × V. 반 걸음의 0은 0 V 단락이다.
- `:micro`: 목표 전류 i_A* = I_m cos θ, i_B* = I_m sin θ, θ = n·90°/N (N = `microsteps`). 이상 전류 제어이고 전압은
  ±V_s로 제한된다. 상마다 모드가 i = i* (목표), V = +V_s (전류가 목표에 못 미침), V = −V_s (넘음) 중 하나이고
  |V| = V_s 또는 i = i*에서 감시 함수로 바꾼다.
- `simulation=:averaged`: V_A = ± S (v_ENA − v_REF) (반 걸음이면 절반, REV가 높으면 음), V_B = V. 숫자가 초당 걸음 수다.

V는 `output_voltage_V`, V_s는 `supply_voltage_V`다. `power_supply=:external`이면 둘 다 v_VM − v_GND이고, VM으로 들어가
GND로 나오는 전류는 전력 보존 I_M = (V_A i_A + V_B i_B)/(v_VM − v_GND)다.
"""
struct StepperMotorDriver <: EEStepperDriver
    averaged::Bool
    mode_name::Symbol
    enable_threshold_V::Float64
    reverse_threshold_V::Float64
    output_voltage_V::Float64
    supply_voltage_V::Float64
    microsteps::Int
    maximum_current_A::Float64
    step_rate_sensitivity_Hz_V::Float64
    external_supply::Bool
end

function StepperMotorDriver(; simulation=:stepping, stepping_mode=:full, enable_threshold_V=2.5,
        reverse_threshold_V=2.5, output_voltage_V=10, supply_voltage_V=10, microsteps=4, maximum_current_A=1.2,
        step_rate_sensitivity_Hz_V=10, power_supply=:internal)
    ee_stepper_symbol(simulation, (:stepping, :averaged), :simulation)
    ee_stepper_symbol(power_supply, (:internal, :external), :power_supply)
    averaged = simulation == :averaged
    ee_stepper_symbol(stepping_mode, averaged ? (:full, :half) : (:full, :half, :micro), :stepping_mode)
    if averaged && power_supply == :external
        throw(ArgumentError("power_supply = :external needs simulation = :stepping"))
    end
    count = Int(microsteps)
    if count < 1 || !ispow2(count)
        throw(ArgumentError("microsteps must be a positive power of two"))
    end
    return StepperMotorDriver(averaged, stepping_mode, positive_electrical_parameter(enable_threshold_V, :enable_threshold_V),
        positive_electrical_parameter(reverse_threshold_V, :reverse_threshold_V),
        positive_electrical_parameter(output_voltage_V, :output_voltage_V),
        positive_electrical_parameter(supply_voltage_V, :supply_voltage_V), count,
        positive_electrical_parameter(maximum_current_A, :maximum_current_A),
        positive_electrical_parameter(step_rate_sensitivity_Hz_V, :step_rate_sensitivity_Hz_V), power_supply == :external)
end

"""
    UnipolarStepperMotorDriver(; simulation=:stepping, stepping_mode=:full, enable_threshold_V=2.5,
        reverse_threshold_V=2.5, output_voltage_V=10, step_rate_sensitivity_Hz_V=10)

Unipolar Stepper Motor Driver다. 포트 (ENA, REF, REV, A+, A0, A−, B+, B0, B−). 여섯 출력 단자는 접지 기준 이상 전압원이고
내부 미지수는 단자에서 나가는 전류다.

- 걸음 순서와 방향은 `StepperMotorDriver`의 `:full`, `:half`와 같다. 가운데 탭 A0, B0은 V다. A 부호가 +이면 A− = 0,
  A+ = V, −이면 A+ = 0, A− = V, 0이면 둘 다 V다 (B도 같다).
- `simulation=:averaged`: A+ = ± S (v_ENA − v_REF) (반 걸음이면 절반), B+ = V, 나머지는 0 V다.
"""
struct UnipolarStepperMotorDriver <: EEStepperDriver
    averaged::Bool
    mode_name::Symbol
    enable_threshold_V::Float64
    reverse_threshold_V::Float64
    output_voltage_V::Float64
    step_rate_sensitivity_Hz_V::Float64
end

function UnipolarStepperMotorDriver(; simulation=:stepping, stepping_mode=:full, enable_threshold_V=2.5,
        reverse_threshold_V=2.5, output_voltage_V=10, step_rate_sensitivity_Hz_V=10)
    ee_stepper_symbol(simulation, (:stepping, :averaged), :simulation)
    ee_stepper_symbol(stepping_mode, (:full, :half), :stepping_mode)
    return UnipolarStepperMotorDriver(simulation == :averaged, stepping_mode,
        positive_electrical_parameter(enable_threshold_V, :enable_threshold_V),
        positive_electrical_parameter(reverse_threshold_V, :reverse_threshold_V),
        positive_electrical_parameter(output_voltage_V, :output_voltage_V),
        positive_electrical_parameter(step_rate_sensitivity_Hz_V, :step_rate_sensitivity_Hz_V))
end

ee_stepper_external(component::StepperMotorDriver) = component.external_supply
ee_stepper_external(::UnipolarStepperMotorDriver) = false

function port_domains(component::StepperMotorDriver)
    ports = ntuple(_ -> Electrical, 7)
    return component.external_supply ? (ports..., Electrical, Electrical) : ports
end
port_domains(::UnipolarStepperMotorDriver) = ntuple(_ -> Electrical, 9)
component_internals(::StepperMotorDriver) = 2
component_internals(::UnipolarStepperMotorDriver) = 6
is_linear(::EEStepperDriver) = false

# 한 바퀴의 걸음 수.
function ee_stepper_cycle(component::EEStepperDriver)
    if component.mode_name == :half
        return 8
    elseif component.mode_name == :micro
        return 4 * component.microsteps
    end
    return 4
end

# 모드: 걸음 방식 0 = 시작, 그다음 1 + 2·걸음 번호 + (ENA 높음). 평균 방식 1 = 정방향, 2 = 역방향.
# 마이크로스텝은 상마다 전류 제어 상태 (0 = 목표 전류, 1 = +V_s 포화, 2 = −V_s 포화)를 더한다:
# 모드 = 1 + 2·걸음 번호 + (ENA 높음) + 2·(한 바퀴 걸음 수)·(3 s_A + s_B).
component_guards(component::EEStepperDriver) = component.mode_name == :micro ? 3 : 1
guard_directions(component::EEStepperDriver) = component.mode_name == :micro ? (1, 1, 1) : (1,)
crosses_from_rest(::EEStepperDriver) = true
# 마이크로스텝은 걸음 사건 뒤 같은 순간에 전류 제어 상태 (포화 ↔ 목표)를 다시 맞춘다.
rechecks_after_event(component::EEStepperDriver) = component.mode_name == :micro
initial_mode(::EEStepperDriver) = 0

ee_stepper_logic_V(view, point, k) = across(point, view, k) - across(point, view, 2)

const EE_STEPPER_REGULATING = 0
const EE_STEPPER_HIGH = 1
const EE_STEPPER_LOW = 2

# (걸음 번호, ENA 높음, (s_A, s_B)).
function ee_stepper_decode(component::EEStepperDriver, mode)
    if mode == 0
        return 0, false, (EE_STEPPER_REGULATING, EE_STEPPER_REGULATING)
    end
    span = 2 * ee_stepper_cycle(component)
    base = mod(mode - 1, span)
    sub = (mode - 1) ÷ span
    return base ÷ 2, isodd(base), (sub ÷ 3, sub % 3)
end

function ee_stepper_encode(component::EEStepperDriver, index, high, regulation)
    span = 2 * ee_stepper_cycle(component)
    return 1 + 2 * index + (high ? 1 : 0) + span * (3 * regulation[1] + regulation[2])
end

ee_stepper_limit_V(component::StepperMotorDriver, view, point) =
    component.external_supply ? across(point, view, 8) - across(point, view, 9) : component.supply_voltage_V
ee_stepper_phase_V(view, point, phase) = across(point, view, 2 + 2 * phase) - across(point, view, 3 + 2 * phase)

function ee_stepper_target_A(component::EEStepperDriver, index, phase)
    angle = index * (pi / 2) / component.microsteps
    return component.maximum_current_A * (phase == 1 ? cos(angle) : sin(angle))
end

# 목표 전류를 바꾼 뒤의 전류 제어 상태: 지금 전류가 목표에 못 미치면 +V_s 포화, 넘으면 −V_s 포화.
function ee_stepper_regulation(component::EEStepperDriver, index, view, point)
    states = map((1, 2)) do phase
        difference = ee_stepper_target_A(component, index, phase) - internal(point, view, phase)
        difference > 0 ? EE_STEPPER_HIGH : (difference < 0 ? EE_STEPPER_LOW : EE_STEPPER_REGULATING)
    end
    return (states[1], states[2])
end

@inline function guards!(values, component::EEStepperDriver, view, point, mode)
    if mode == 0
        values[view.guards[1]] = 1.0
        for k in 2:component_guards(component)
            values[view.guards[k]] = -1.0
        end
        return nothing
    end
    if component.averaged
        margin = ee_stepper_logic_V(view, point, 3) - component.reverse_threshold_V
        values[view.guards[1]] = threshold_guard(margin, mode == 2)
        return nothing
    end
    index, high, regulation = ee_stepper_decode(component, mode)
    margin = ee_stepper_logic_V(view, point, 1) - component.enable_threshold_V
    values[view.guards[1]] = threshold_guard(margin, high)
    if component.mode_name == :micro
        limit_V = ee_stepper_limit_V(component, view, point)
        for phase in 1:2
            target_A = ee_stepper_target_A(component, index, phase)
            current_A = internal(point, view, phase)
            phase_V = ee_stepper_phase_V(view, point, phase)
            if regulation[phase] == EE_STEPPER_HIGH
                value = current_A - target_A
            elseif regulation[phase] == EE_STEPPER_LOW
                value = target_A - current_A
            else
                value = abs(phase_V) - limit_V
            end
            values[view.guards[1 + phase]] = value == 0 && regulation[phase] != EE_STEPPER_REGULATING ?
                nextfloat(0.0) : value
        end
    end
    return nothing
end

function next_mode(component::EEStepperDriver, mode, guard, view, point)
    reverse = ee_stepper_logic_V(view, point, 3) > component.reverse_threshold_V
    if component.averaged
        return reverse ? 2 : 1
    end
    micro = component.mode_name == :micro
    if mode == 0
        enabled = ee_stepper_logic_V(view, point, 1) > component.enable_threshold_V
        regulation = micro ? ee_stepper_regulation(component, 0, view, point) :
            (EE_STEPPER_REGULATING, EE_STEPPER_REGULATING)
        return ee_stepper_encode(component, 0, enabled, regulation)
    end
    index, high, regulation = ee_stepper_decode(component, mode)
    if guard == 1
        if high
            # ENA가 내려감: 걸음 없이 낮음으로.
            return ee_stepper_encode(component, index, false, regulation)
        end
        # ENA가 올라감: 한 걸음 (REV가 높으면 거꾸로).
        index = mod(index + (reverse ? -1 : 1), ee_stepper_cycle(component))
        if micro
            regulation = ee_stepper_regulation(component, index, view, point)
        end
        return ee_stepper_encode(component, index, true, regulation)
    end
    phase = guard - 1
    states = collect(regulation)
    if states[phase] == EE_STEPPER_REGULATING
        states[phase] = ee_stepper_phase_V(view, point, phase) > 0 ? EE_STEPPER_HIGH : EE_STEPPER_LOW
    else
        states[phase] = EE_STEPPER_REGULATING
    end
    return ee_stepper_encode(component, index, high, (states[1], states[2]))
end

next_mode(component::EEStepperDriver, mode, guard) =
    throw(ArgumentError("stepper drivers need the network point for their events"))

ee_stepper_index(component, mode) = ee_stepper_decode(component, mode)[1]

function ee_stepper_signs(component::EEStepperDriver, mode)
    index = ee_stepper_index(component, mode)
    return component.mode_name == :half ? EE_HALF_STEP_SIGNS[index + 1] : EE_FULL_STEP_SIGNS[index + 1]
end

# 평균 방식 A 값 (S (v_ENA − v_REF), 반 걸음이면 절반, 역방향이면 음)과 그 기울기 계수.
function ee_stepper_average_gain(component::EEStepperDriver, mode)
    gain = component.step_rate_sensitivity_Hz_V
    if component.mode_name == :half
        gain /= 2
    end
    return mode == 2 ? -gain : gain
end

@inline function evaluate!(residual, jacobian, component::StepperMotorDriver, view, point, mode)
    external = component.external_supply
    supply_V = external ? across(point, view, 8) - across(point, view, 9) : component.output_voltage_V
    limit_V = external ? supply_V : component.supply_voltage_V
    power_W = 0.0
    for phase in 1:2
        positive = 2 + 2 * phase
        negative = positive + 1
        current_A = internal(point, view, phase)
        phase_V = across(point, view, positive) - across(point, view, negative)
        power_W += phase_V * current_A
        # 전류 i는 + 단자에서 나가 − 단자로 돌아온다.
        add_flow!(residual, view, positive, -current_A)
        add_flow!(residual, view, negative, current_A)
        add_jacobian!(jacobian, port_node(view, positive), view.internals[phase], -1.0)
        add_jacobian!(jacobian, port_node(view, negative), view.internals[phase], 1.0)
        row = view.internals[phase]
        if component.averaged
            if phase == 1
                gain = ee_stepper_average_gain(component, mode)
                add_equation!(residual, view, phase, phase_V - gain * ee_stepper_logic_V(view, point, 1))
                add_jacobian!(jacobian, row, port_node(view, 1), -gain)
                add_jacobian!(jacobian, row, port_node(view, 2), gain)
            else
                add_equation!(residual, view, phase, phase_V - supply_V)
            end
            stamp_across_difference!(jacobian, view, phase, positive, negative)
        elseif component.mode_name == :micro
            index, _, regulation = ee_stepper_decode(component, mode)
            target_A = ee_stepper_target_A(component, index, phase)
            if mode == 0 && target_A != 0
                # 시작 모드: 목표 방향으로 포화 (다음 모드 정리에서 고른다).
                regulation = phase == 1 ? (target_A > 0 ? EE_STEPPER_HIGH : EE_STEPPER_LOW, regulation[2]) :
                    (regulation[1], target_A > 0 ? EE_STEPPER_HIGH : EE_STEPPER_LOW)
            end
            if regulation[phase] == EE_STEPPER_REGULATING
                add_equation!(residual, view, phase, current_A - target_A)
                add_jacobian!(jacobian, row, view.internals[phase], 1.0)
            else
                sign = regulation[phase] == EE_STEPPER_HIGH ? 1.0 : -1.0
                add_equation!(residual, view, phase, phase_V - sign * limit_V)
                stamp_across_difference!(jacobian, view, phase, positive, negative)
                if external
                    add_jacobian!(jacobian, row, port_node(view, 8), -sign)
                    add_jacobian!(jacobian, row, port_node(view, 9), sign)
                end
            end
        else
            sign = ee_stepper_signs(component, mode)[phase]
            add_equation!(residual, view, phase, phase_V - sign * supply_V)
            stamp_across_difference!(jacobian, view, phase, positive, negative)
            if external && sign != 0
                add_jacobian!(jacobian, row, port_node(view, 8), -sign)
                add_jacobian!(jacobian, row, port_node(view, 9), sign)
            end
        end
    end
    if external
        # 전원 전류 I_M = P / V_s (VM으로 들어가 GND로 나온다).
        # 시작 Newton의 0 V 전원에서는 나눗셈을 피한다 (그때 출력 전력도 0이다).
        supply_V = abs(supply_V) < 1e-12 ? 1e-12 : supply_V
        supply_A = power_W / supply_V
        add_flow!(residual, view, 8, supply_A)
        add_flow!(residual, view, 9, -supply_A)
        for (port, sign) in ((8, 1.0), (9, -1.0))
            node = port_node(view, port)
            for phase in 1:2
                positive = 2 + 2 * phase
                negative = positive + 1
                current_A = internal(point, view, phase)
                phase_V = across(point, view, positive) - across(point, view, negative)
                add_jacobian!(jacobian, node, port_node(view, positive), sign * current_A / supply_V)
                add_jacobian!(jacobian, node, port_node(view, negative), -sign * current_A / supply_V)
                add_jacobian!(jacobian, node, view.internals[phase], sign * phase_V / supply_V)
            end
            add_jacobian!(jacobian, node, port_node(view, 8), -sign * power_W / supply_V^2)
            add_jacobian!(jacobian, node, port_node(view, 9), sign * power_W / supply_V^2)
        end
    end
    return nothing
end

# 단상 단자 값 (A+, A−) 또는 (B+, B−) for 부호.
function ee_unipolar_pair(sign, supply_V)
    if sign > 0
        return supply_V, 0.0
    elseif sign < 0
        return 0.0, supply_V
    end
    return supply_V, supply_V
end

@inline function evaluate!(residual, jacobian, component::UnipolarStepperMotorDriver, view, point, mode)
    supply_V = component.output_voltage_V
    # 단자 순서 (A+, A0, A−, B+, B0, B−) = 포트 4..9.
    targets = zeros(6)
    if component.averaged
        gain = ee_stepper_average_gain(component, mode)
        targets[1] = gain * ee_stepper_logic_V(view, point, 1)
        targets[4] = supply_V
    else
        sign_a, sign_b = ee_stepper_signs(component, mode)
        targets[1], targets[3] = ee_unipolar_pair(sign_a, supply_V)
        targets[4], targets[6] = ee_unipolar_pair(sign_b, supply_V)
        targets[2] = supply_V
        targets[5] = supply_V
    end
    for k in 1:6
        port = 3 + k
        add_flow!(residual, view, port, -internal(point, view, k))
        add_jacobian!(jacobian, port_node(view, port), view.internals[k], -1.0)
        add_equation!(residual, view, k, across(point, view, port) - targets[k])
        add_jacobian!(jacobian, view.internals[k], port_node(view, port), 1.0)
    end
    if component.averaged
        gain = ee_stepper_average_gain(component, mode)
        add_jacobian!(jacobian, view.internals[1], port_node(view, 1), -gain)
        add_jacobian!(jacobian, view.internals[1], port_node(view, 2), gain)
    end
    return nothing
end
