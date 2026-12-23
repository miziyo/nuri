# 작업 311n: Timer (Integrated Circuits, 555 꼴). Base.Timer와 겹치지 않게 ElectricalTimer라 부른다.
#
# 식 출처: MathWorks 문서 (timer)는 구성 (분압기 저항 3개, 비교기 2개, S-R 래치 + 출력 RC, CMOS NOT 출력, 방전 스위치)과
# 매개변수만 글로 준다. 문턱, 우선순위, 지연 모양은 PC Simscape (R2026a) 블랙박스 측정으로 정했다 (자기 말로 정리).

# 모드 비트: 1 = 래치 L (출력 높음), 2 = THRES > V_CONT, 4 = TRIG < V_CONT/2, 8 = RESET < V_CC/2.
const EE_TIMER_LATCH_BIT = 1
const EE_TIMER_THRESHOLD_BIT = 2
const EE_TIMER_TRIGGER_BIT = 4
const EE_TIMER_RESET_BIT = 8

"""
    ElectricalTimer(; supply_voltage_V=15, low_output_V=0, high_output_V=14.1, output_resistance_Ohm=8,
          propagation_delay_s=100e-9, discharge_on_resistance_Ohm=12, discharge_off_resistance_Ohm=500e6,
          divider_resistance_Ohm=5e3)

Simscape Timer 블록이다. 포트 (THRES, TRIG, CONT, RESET, OUT, DISCH), 모든 전압은 회로 기준 (접지)에 대해. 전원·접지 핀은 없고 V_CC는
매개변수다. THRES, TRIG, RESET 입력 전류는 0이다.

    CONT: 분압기 테브난 등가 i_CONT = (v_CONT − 2/3 V_CC)/(2/3 R_DIV)   (포트로 들어가는 전류)
    목표 논리 q* = 0 (RESET < V_CC/2) > 0 (THRES > V_CONT) > 1 (TRIG < V_CONT/2) > L (유지)   (왼쪽이 우선)
    τ du/dt = q* − u   (τ = 전파 지연),   L은 u가 0.5를 지날 때 바뀐다
    OUT: 원천 V_OL + (V_OH − V_OL) clamp(3u − 1, 0, 1)에 직렬 R_OUT
    DISCH: 접지로 R_on (L = 0, 출력 낮음) 또는 R_off (L = 1)

처음 출력은 낮음 (u = 0, L = 0)이다. 비교기는 히스테리시스가 없다. 비교 결과와 L은 모드 비트이고 감시 함수
(THRES − V_CONT, V_CONT/2 − TRIG, V_CC/2 − RESET, u − 0.5)의 양쪽 교차에서 바뀐다.
"""
struct ElectricalTimer <: Component
    supply_voltage_V::Float64
    low_output_V::Float64
    high_output_V::Float64
    output_resistance_Ohm::Float64
    propagation_delay_s::Float64
    discharge_on_resistance_Ohm::Float64
    discharge_off_resistance_Ohm::Float64
    divider_resistance_Ohm::Float64
end

function ElectricalTimer(; supply_voltage_V=15, low_output_V=0, high_output_V=14.1, output_resistance_Ohm=8,
        propagation_delay_s=100e-9, discharge_on_resistance_Ohm=12, discharge_off_resistance_Ohm=500e6,
        divider_resistance_Ohm=5e3)
    low_V = finite_electrical_parameter(low_output_V, :low_output_V)
    high_V = finite_electrical_parameter(high_output_V, :high_output_V)
    if low_V >= high_V
        throw(ArgumentError("low_output_V must be less than high_output_V"))
    end
    return ElectricalTimer(positive_electrical_parameter(supply_voltage_V, :supply_voltage_V), low_V, high_V,
        positive_electrical_parameter(output_resistance_Ohm, :output_resistance_Ohm),
        positive_electrical_parameter(propagation_delay_s, :propagation_delay_s),
        positive_electrical_parameter(discharge_on_resistance_Ohm, :discharge_on_resistance_Ohm),
        positive_electrical_parameter(discharge_off_resistance_Ohm, :discharge_off_resistance_Ohm),
        positive_electrical_parameter(divider_resistance_Ohm, :divider_resistance_Ohm))
end

port_domains(::ElectricalTimer) = ntuple(_ -> Electrical, 6)
component_states(::ElectricalTimer) = 1
component_guards(::ElectricalTimer) = 4
guard_directions(::ElectricalTimer) = (0, 0, 0, 0)
initial_states(::ElectricalTimer) = [0.0]
is_linear(::ElectricalTimer) = false

# 감시 함수 k가 바뀌면 그 비트를 뒤집는다 (1: THRES, 2: TRIG, 3: RESET, 4: 래치).
function next_mode(::ElectricalTimer, mode, guard)
    bits = (EE_TIMER_THRESHOLD_BIT, EE_TIMER_TRIGGER_BIT, EE_TIMER_RESET_BIT, EE_TIMER_LATCH_BIT)
    return xor(mode, bits[guard])
end

@inline ee_timer_bit(mode, bit) = (mode & bit) != 0

# 비교 비트 (THRES, TRIG, RESET)는 포트 전압에서 다시 정하고, 래치 비트는 사건에서만 바뀐다.
function settled_mode(component::ElectricalTimer, view, point, mode)
    control_V = across(point, view, 3)
    settled = mode & EE_TIMER_LATCH_BIT
    if across(point, view, 1) > control_V
        settled |= EE_TIMER_THRESHOLD_BIT
    end
    if across(point, view, 2) < control_V / 2
        settled |= EE_TIMER_TRIGGER_BIT
    end
    if across(point, view, 4) < component.supply_voltage_V / 2
        settled |= EE_TIMER_RESET_BIT
    end
    return settled
end

@inline function guards!(values, component::ElectricalTimer, view, point, mode)
    control_V = across(point, view, 3)
    values[view.guards[1]] = across(point, view, 1) - control_V
    values[view.guards[2]] = control_V / 2 - across(point, view, 2)
    values[view.guards[3]] = component.supply_voltage_V / 2 - across(point, view, 4)
    values[view.guards[4]] = state(point, view, 1) - 0.5
    return nothing
end

"""
    timer_target(mode)

목표 논리 q* (0 또는 1)다. RESET > THRES > TRIG > 유지 순서다.
"""
function timer_target(mode)
    if ee_timer_bit(mode, EE_TIMER_RESET_BIT)
        return 0.0
    elseif ee_timer_bit(mode, EE_TIMER_THRESHOLD_BIT)
        return 0.0
    elseif ee_timer_bit(mode, EE_TIMER_TRIGGER_BIT)
        return 1.0
    end
    return ee_timer_bit(mode, EE_TIMER_LATCH_BIT) ? 1.0 : 0.0
end

"""
    timer_output_source_V(component, u)

출력 원천 전압 V_OL + (V_OH − V_OL) clamp(3u − 1, 0, 1) [V]이다.
"""
timer_output_source_V(component::ElectricalTimer, u) =
    component.low_output_V + (component.high_output_V - component.low_output_V) * clamp(3u - 1, 0.0, 1.0)

@inline function evaluate!(residual, jacobian, component::ElectricalTimer, view, point, mode)
    # CONT 분압기 테브난 등가.
    divider_S = 1.5 / component.divider_resistance_Ohm
    control_open_V = 2 / 3 * component.supply_voltage_V
    add_flow!(residual, view, 3, divider_S * (across(point, view, 3) - control_open_V))
    add_jacobian!(jacobian, port_node(view, 3), port_node(view, 3), divider_S)
    # OUT: 원천 + R_OUT.
    output_S = 1 / component.output_resistance_Ohm
    source_V = timer_output_source_V(component, state(point, view, 1))
    add_flow!(residual, view, 5, output_S * (across(point, view, 5) - source_V))
    add_jacobian!(jacobian, port_node(view, 5), port_node(view, 5), output_S)
    # DISCH: L = 0이면 켜짐.
    latched = ee_timer_bit(mode, EE_TIMER_LATCH_BIT)
    discharge_S = 1 / (latched ? component.discharge_off_resistance_Ohm : component.discharge_on_resistance_Ohm)
    add_flow!(residual, view, 6, discharge_S * across(point, view, 6))
    add_jacobian!(jacobian, port_node(view, 6), port_node(view, 6), discharge_S)
    return nothing
end

@inline function state_derivatives!(dx, component::ElectricalTimer, view, point, mode)
    dx[view.states[1]] = (timer_target(mode) - state(point, view, 1)) / component.propagation_delay_s
    return nothing
end
