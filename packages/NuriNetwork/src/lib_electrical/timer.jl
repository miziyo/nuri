# 작업 311n: Timer (Integrated Circuits, 555 꼴). Base.Timer와 겹치지 않게 ElectricalTimer라 부른다.
#
# 식 출처: MathWorks 문서 (timer)는 구성 (분압기 저항 3개, 비교기 2개, S-R 래치 + 출력 RC, CMOS NOT 출력, 방전 스위치)과
# 매개변수만 글로 준다. 문턱, 우선순위, 게이트 식은 PC Simscape (R2026a) 블랙박스 측정과 T1·T2 기록 비교로 정했다.

# 모드 비트. 1 = 방전 꺼짐 (u ≥ 0.5), 2 = THRES > V_CONT, 4 = TRIG < V_CONT/2, 8 = RESET < V_CC/2.
# 16 이상은 식이 꺾이는 점만 알리는 비트다 (식에는 쓰지 않음, 적분기가 꺾인 점에서 멈추게 한다).
const EE_TIMER_LATCH_BIT = 1
const EE_TIMER_THRESHOLD_BIT = 2
const EE_TIMER_TRIGGER_BIT = 4
const EE_TIMER_RESET_BIT = 8
const EE_TIMER_GUARD_BITS = (EE_TIMER_THRESHOLD_BIT, EE_TIMER_TRIGGER_BIT, EE_TIMER_RESET_BIT, EE_TIMER_LATCH_BIT,
    16, 32, 64, 128, 256)

"""
    ElectricalTimer(; supply_voltage_V=15, low_output_V=0, high_output_V=14.1, output_resistance_Ohm=8,
          propagation_delay_s=100e-9, discharge_on_resistance_Ohm=12, discharge_off_resistance_Ohm=500e6,
          divider_resistance_Ohm=5e3)

Simscape Timer 블록이다. 포트 (THRES, TRIG, CONT, RESET, OUT, DISCH), 모든 전압은 회로 기준 (접지)에 대해.
전원·접지 핀은 없고 V_CC는 매개변수다. THRES, TRIG, RESET 입력 전류는 0이다. c(x) = clamp(3x − 1, 0, 1)이다.

    CONT: 분압기 테브난 등가 i_CONT = (v_CONT − 2/3 V_CC)/(2/3 R_DIV)   (포트로 들어가는 전류)
    세트 A = c(v_RESET/V_CC) (TRIG < V_CONT/2일 때), 아니면 0
    지움 B = (THRES > V_CONT) 또는 (RESET < V_CC/2)
    목표 q = 0 (B), 아니면 min(1, c(A) + c(u))
    τ du/dt = q − u   (τ = 전파 지연)
    OUT: 원천 V_OL + (V_OH − V_OL) c(u)에 직렬 R_OUT
    DISCH: 접지로 R_on (u < 0.5) 또는 R_off (u ≥ 0.5)

기억은 c(u) 항이 한다 (u = 0.5는 불안정한 균형점). 처음 출력은 낮음 (u = 0)이다. 비교기는 히스테리시스가 없다.
비교 결과와 방전 스위치는 모드 비트이고, 감시 함수 (THRES − V_CONT, V_CONT/2 − TRIG, V_CC/2 − RESET, u − 0.5)의
양쪽 교차에서 바뀐다. c의 꺾인 점 (u = 1/3, 2/3, RESET = 5/9·V_CC, 2/3·V_CC)과 c(A) + c(u) = 1에도 감시 함수를 둔다.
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
component_guards(::ElectricalTimer) = 9
guard_directions(::ElectricalTimer) = ntuple(_ -> 0, 9)
initial_states(::ElectricalTimer) = [0.0]
is_linear(::ElectricalTimer) = false

# 감시 함수 k가 바뀌면 그 비트를 뒤집는다.
next_mode(::ElectricalTimer, mode, guard) = xor(mode, EE_TIMER_GUARD_BITS[guard])

@inline ee_timer_bit(mode, bit) = (mode & bit) != 0
@inline ee_timer_gate(x) = clamp(3x - 1, 0.0, 1.0)

# 비교 비트는 포트 전압에서 다시 정하고, 방전 비트와 꺾임 비트는 사건에서만 바뀐다.
function settled_mode(component::ElectricalTimer, view, point, mode)
    control_V = across(point, view, 3)
    settled = mode & ~(EE_TIMER_THRESHOLD_BIT | EE_TIMER_TRIGGER_BIT | EE_TIMER_RESET_BIT)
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

"""
    timer_set_signal(component, reset_V, mode)

c(A) [-]: TRIG 비트가 서면 A = c(v_RESET/V_CC), 아니면 0.
"""
function timer_set_signal(component::ElectricalTimer, reset_V, mode)
    if ee_timer_bit(mode, EE_TIMER_TRIGGER_BIT)
        return ee_timer_gate(ee_timer_gate(reset_V / component.supply_voltage_V))
    end
    return 0.0
end

@inline function guards!(values, component::ElectricalTimer, view, point, mode)
    control_V = across(point, view, 3)
    reset_ratio = across(point, view, 4) / component.supply_voltage_V
    u = state(point, view, 1)
    values[view.guards[1]] = across(point, view, 1) - control_V
    values[view.guards[2]] = control_V / 2 - across(point, view, 2)
    values[view.guards[3]] = 0.5 - reset_ratio
    values[view.guards[4]] = u - 0.5
    values[view.guards[5]] = u - 1 / 3
    values[view.guards[6]] = u - 2 / 3
    values[view.guards[7]] = reset_ratio - 5 / 9
    values[view.guards[8]] = reset_ratio - 2 / 3
    values[view.guards[9]] = timer_set_signal(component, across(point, view, 4), mode) + ee_timer_gate(u) - 1
    return nothing
end

"""
    timer_target(component, reset_V, u, mode)

목표 q: 지움 (THRES 또는 RESET 비트)이면 0, 아니면 min(1, c(A) + c(u)).
"""
function timer_target(component::ElectricalTimer, reset_V, u, mode)
    if ee_timer_bit(mode, EE_TIMER_RESET_BIT) || ee_timer_bit(mode, EE_TIMER_THRESHOLD_BIT)
        return 0.0
    end
    return min(1.0, timer_set_signal(component, reset_V, mode) + ee_timer_gate(u))
end

"""
    timer_output_source_V(component, u)

출력 원천 전압 V_OL + (V_OH − V_OL) c(u) [V]이다.
"""
timer_output_source_V(component::ElectricalTimer, u) =
    component.low_output_V + (component.high_output_V - component.low_output_V) * ee_timer_gate(u)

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
    # DISCH: u < 0.5 (방전 비트 꺼짐)이면 켜짐.
    latched = ee_timer_bit(mode, EE_TIMER_LATCH_BIT)
    discharge_S = 1 / (latched ? component.discharge_off_resistance_Ohm : component.discharge_on_resistance_Ohm)
    add_flow!(residual, view, 6, discharge_S * across(point, view, 6))
    add_jacobian!(jacobian, port_node(view, 6), port_node(view, 6), discharge_S)
    return nothing
end

@inline function state_derivatives!(dx, component::ElectricalTimer, view, point, mode)
    u = state(point, view, 1)
    target = timer_target(component, across(point, view, 4), u, mode)
    dx[view.states[1]] = (target - u) / component.propagation_delay_s
    return nothing
end
