# 작업 320b: Simscape Battery Cyclers (Charger, Discharger, Cycler).
#
# 식 출처: PC의 batt_lib 원본을 제 말로 옮긴 수학 명세 (원본 코드는 저장소에 넣지 않는다).
# 세 블록 모두 포트 (p, n)이고, 내부 미지수 i는 p → 블록 → n 방향 전류 (p로 들어가는 흐름)다. v = v_p − v_n.

# 모드 단계: 0 꺼짐 (i = 0), 1 정전류, 2 정전압.
const BATTERY_CYCLER_OFF = 0
const BATTERY_CYCLER_CURRENT = 1
const BATTERY_CYCLER_VOLTAGE = 2
const BATTERY_TRIGGER_THRESHOLD = 0.5

# i = 0, i = 값, v = 값 중 하나를 내부 식으로 쓴다.
@inline function battery_cycler_stamp!(residual, jacobian, view, point, phase, current_A, voltage_V)
    branch_A = internal(point, view, 1)
    add_flow!(residual, view, 1, branch_A)
    add_flow!(residual, view, 2, -branch_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    if phase == BATTERY_CYCLER_VOLTAGE
        add_equation!(residual, view, 1, across_difference(point, view) - voltage_V)
        stamp_across_difference!(jacobian, view, 1, 1, 2)
    else
        target_A = phase == BATTERY_CYCLER_CURRENT ? current_A : 0.0
        add_equation!(residual, view, 1, branch_A - target_A)
        add_jacobian!(jacobian, view.internals[1], view.internals[1], 1.0)
    end
    return nothing
end

# 모드 m = 단계 + 3 a (a = 1이면 트리거 입력이 이미 높아 이번 상승 에지는 쓰였다).
battery_cycler_phase(mode) = mode % 3
battery_trigger_high(mode) = mode >= 3
battery_cycler_mode(phase, high) = phase + 3 * Int(high)

"""
    BatteryCharger(; charging_current_A=5, voltage_threshold_V=12, charging_voltage_V=12, current_threshold_A=0.5)

Simscape Battery Charger (CC-CV)다. 포트 (p, n), 입력 트리거. 단계는

    꺼짐: i = 0,   정전류: i = −I_cc,   정전압: v = V_cv

이고 (i < 0이면 p에 이은 전지를 충전), 바뀜은 꺼짐 → 정전류 (트리거가 0.5를 위로 넘는 에지, 또는 시작에서 이미 높음),
정전류 → 정전압 (v ≥ V_th), 정전압 → 꺼짐 (−i ≤ I_end)이다. 꺼짐이 아닐 때의 새 트리거는 무시한다.
같은 순간에 꺼짐 → 정전류 → 정전압이 이어질 수 있다. 처음 단계는 꺼짐이다.
"""
struct BatteryCharger <: Component
    charging_current_A::Float64
    voltage_threshold_V::Float64
    charging_voltage_V::Float64
    current_threshold_A::Float64

    function BatteryCharger(; charging_current_A=5, voltage_threshold_V=12, charging_voltage_V=12,
                            current_threshold_A=0.5)
        return new(ee_positive_parameter(charging_current_A, :charging_current_A),
            ee_positive_parameter(voltage_threshold_V, :voltage_threshold_V),
            ee_positive_parameter(charging_voltage_V, :charging_voltage_V),
            ee_positive_parameter(current_threshold_A, :current_threshold_A))
    end
end

"""
    BatteryDischarger(; discharging_current_A=5, voltage_threshold_V=10)

Simscape Battery Discharger다. 포트 (p, n), 입력 트리거. 꺼짐 (i = 0)과 정전류 (i = +I_dc, 전지 방전) 두 단계이고,
꺼짐 → 정전류는 트리거 상승 에지, 정전류 → 꺼짐은 v ≤ V_th다.
"""
struct BatteryDischarger <: Component
    discharging_current_A::Float64
    voltage_threshold_V::Float64

    function BatteryDischarger(; discharging_current_A=5, voltage_threshold_V=10)
        return new(ee_positive_parameter(discharging_current_A, :discharging_current_A),
            ee_positive_parameter(voltage_threshold_V, :voltage_threshold_V))
    end
end

const BatteryTriggeredCycler = Union{BatteryCharger, BatteryDischarger}

port_domains(::BatteryTriggeredCycler) = (Electrical, Electrical)
component_internals(::BatteryTriggeredCycler) = 1
component_inputs(::BatteryTriggeredCycler) = 1
component_guards(::BatteryCharger) = 3
component_guards(::BatteryDischarger) = 2
# 감시 함수 1 (트리거)은 양방향 (settled_mode), 나머지는 위로 넘을 때만.
guard_directions(::BatteryCharger) = (0, 1, 1)
guard_directions(::BatteryDischarger) = (0, 1)
is_linear(::BatteryTriggeredCycler) = false

# 정전류 단계로 들어간 뒤 같은 순간에 이어지는 바뀜 (충전기: v ≥ V_th이면 정전압).
function battery_cycler_after_start(component::BatteryCharger, view, point)
    if across_difference(point, view) >= component.voltage_threshold_V
        return BATTERY_CYCLER_VOLTAGE
    end
    return BATTERY_CYCLER_CURRENT
end

function battery_cycler_after_start(component::BatteryDischarger, view, point)
    if across_difference(point, view) <= component.voltage_threshold_V
        return BATTERY_CYCLER_OFF
    end
    return BATTERY_CYCLER_CURRENT
end

# 트리거 입력으로 모드를 정리한다: 상승 에지에서 꺼짐이면 시작하고, 입력이 내려가면 에지 기억을 지운다.
function settled_mode(component::BatteryTriggeredCycler, view, point, mode)
    phase = battery_cycler_phase(mode)
    high = battery_trigger_high(mode)
    if input(point, view, 1) > BATTERY_TRIGGER_THRESHOLD
        if !high
            high = true
            if phase == BATTERY_CYCLER_OFF
                phase = battery_cycler_after_start(component, view, point)
            end
        end
    else
        high = false
    end
    return battery_cycler_mode(phase, high)
end

function next_mode(component::BatteryCharger, mode, guard, view, point)
    phase = battery_cycler_phase(mode)
    high = battery_trigger_high(mode)
    if guard == 2 && phase == BATTERY_CYCLER_CURRENT
        return battery_cycler_mode(BATTERY_CYCLER_VOLTAGE, high)
    elseif guard == 3 && phase == BATTERY_CYCLER_VOLTAGE
        return battery_cycler_mode(BATTERY_CYCLER_OFF, high)
    end
    return mode
end

function next_mode(component::BatteryDischarger, mode, guard, view, point)
    if guard == 2 && battery_cycler_phase(mode) == BATTERY_CYCLER_CURRENT
        return battery_cycler_mode(BATTERY_CYCLER_OFF, battery_trigger_high(mode))
    end
    return mode
end

@inline function guards!(values, component::BatteryCharger, view, point, mode)
    values[view.guards[1]] = input(point, view, 1) - BATTERY_TRIGGER_THRESHOLD
    # v − V_th (정전류 → 정전압), I_end + i = I_end − (−i) (정전압 → 꺼짐).
    values[view.guards[2]] = across_difference(point, view) - component.voltage_threshold_V
    values[view.guards[3]] = component.current_threshold_A + internal(point, view, 1)
    return nothing
end

@inline function guards!(values, component::BatteryDischarger, view, point, mode)
    values[view.guards[1]] = input(point, view, 1) - BATTERY_TRIGGER_THRESHOLD
    values[view.guards[2]] = component.voltage_threshold_V - across_difference(point, view)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::BatteryCharger, view, point, mode)
    return battery_cycler_stamp!(residual, jacobian, view, point, battery_cycler_phase(mode),
        -component.charging_current_A, component.charging_voltage_V)
end

@inline function evaluate!(residual, jacobian, component::BatteryDischarger, view, point, mode)
    return battery_cycler_stamp!(residual, jacobian, view, point, battery_cycler_phase(mode),
        component.discharging_current_A, 0.0)
end

"""
    BatteryCycler(; current_option=:discharge, configuration=:cycler)

Simscape Battery Cycler다. 포트 (p, n). `configuration`과 입력:

- `:galvanostat` (입력 iT): i = s iT
- `:potentiostat` (입력 vT): v = vT
- `:cycler` (입력 iT, vT, c): c < 1이면 i = 0, 1 ≤ c < 2이면 i = s iT, c ≥ 2이면 v = vT

s는 `current_option`이 `:discharge`면 +1 (iT > 0이면 p에 이은 전지 방전), `:charge`면 −1 (iT > 0이면 충전)이다.
자동 CC-CV 논리는 없고 c 전환은 바깥 신호가 정한다.
"""
struct BatteryCycler <: Component
    current_sign::Float64
    configuration::Symbol

    function BatteryCycler(; current_option=:discharge, configuration=:cycler)
        if current_option ∉ (:discharge, :charge)
            throw(ArgumentError("current_option must be :discharge or :charge"))
        end
        if configuration ∉ (:cycler, :galvanostat, :potentiostat)
            throw(ArgumentError("configuration must be :cycler, :galvanostat or :potentiostat"))
        end
        return new(current_option == :discharge ? 1.0 : -1.0, configuration)
    end
end

port_domains(::BatteryCycler) = (Electrical, Electrical)
component_internals(::BatteryCycler) = 1
component_inputs(component::BatteryCycler) = component.configuration == :cycler ? 3 : 1
component_guards(component::BatteryCycler) = component.configuration == :cycler ? 2 : 0
guard_directions(component::BatteryCycler) = component.configuration == :cycler ? (0, 0) : ()

function settled_mode(component::BatteryCycler, view, point, mode)
    selector = input(point, view, 3)
    if selector < 1
        return BATTERY_CYCLER_OFF
    elseif selector < 2
        return BATTERY_CYCLER_CURRENT
    end
    return BATTERY_CYCLER_VOLTAGE
end

@inline function guards!(values, component::BatteryCycler, view, point, mode)
    if component.configuration == :cycler
        values[view.guards[1]] = input(point, view, 3) - 1
        values[view.guards[2]] = input(point, view, 3) - 2
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::BatteryCycler, view, point, mode)
    if component.configuration == :galvanostat
        return battery_cycler_stamp!(residual, jacobian, view, point, BATTERY_CYCLER_CURRENT,
            component.current_sign * input(point, view, 1), 0.0)
    elseif component.configuration == :potentiostat
        return battery_cycler_stamp!(residual, jacobian, view, point, BATTERY_CYCLER_VOLTAGE, 0.0,
            input(point, view, 1))
    end
    return battery_cycler_stamp!(residual, jacobian, view, point, mode,
        component.current_sign * input(point, view, 1), input(point, view, 2))
end
