# 비열식 IGBT의 게이트 지연과 전압 전환을 사건으로 푼다.
# 식과 제한은 MathWorks 공개 N-Channel IGBT 설명과 독립 저항 회로 측정에 따른다.

const EE_IGBT_OFF = 0
const EE_IGBT_WAIT_ON = 1
const EE_IGBT_TURN_ON = 2
const EE_IGBT_ON = 3
const EE_IGBT_WAIT_OFF = 4
const EE_IGBT_TURN_OFF = 5

"""
    EventIGBT(; current_A, voltage_V, threshold_V, off_conductance_S, miller_resistance_Ohm,
        turn_on_delay_s, rise_time_s, turn_off_delay_s, fall_time_s, measurement_voltage_V)

열 단자가 없는 사건 기반 N채널 IGBT다. 포트 (G, C, E)는 게이트, 컬렉터, 이미터 순이다. i_G = 0이다.
차단할 때 i_C = G_off v_CE, 도통할 때 v_CE = 표(i_C)다. 표는 원점에서 시작하고 두 축 모두 증가한다.
게이트 문턱을 지난 뒤 지정한 지연을 두고 전압을 바꾼다. 켤 때는 전압 기울기 −V_m/t_r에 밀러 저항을
직렬로 더하고 끌 때는 +V_m/t_f로 올린다. 다음 특성과 만나는 순간 전환을 끝낸다.
전환 중 들어온 명령은 전환이 끝날 때 다시 확인한다. 처음부터 게이트가 높으면 도통 상태로 시작한다.
전하 저장, 스위칭 손실 또는 병렬 소자 사이의 전류 분배를 예측하는 모델이 아니다.
"""
struct EventIGBT <: Component
    current_A::Vector{Float64}
    voltage_V::Vector{Float64}
    threshold_V::Float64
    off_conductance_S::Float64
    miller_resistance_Ohm::Float64
    turn_on_delay_s::Float64
    rise_time_s::Float64
    turn_off_delay_s::Float64
    fall_time_s::Float64
    measurement_voltage_V::Float64

    function EventIGBT(; current_A, voltage_V, threshold_V, off_conductance_S, miller_resistance_Ohm,
            turn_on_delay_s, rise_time_s, turn_off_delay_s, fall_time_s, measurement_voltage_V)
        currents = ee_increasing_points(current_A, :current_A)
        voltages = ee_increasing_points(voltage_V, :voltage_V)
        if length(currents) != length(voltages)
            throw(ArgumentError("전류와 전압의 표 크기가 다릅니다."))
        end
        if !iszero(first(currents)) || !iszero(first(voltages))
            throw(ArgumentError("전류와 전압 표의 첫 점은 (0 A, 0 V)여야 합니다."))
        end
        off_S = positive_electrical_parameter(off_conductance_S, :off_conductance_S)
        for i in 2:length(currents)
            if currents[i] <= off_S * voltages[i]
                throw(ArgumentError("도통 전류는 같은 전압의 차단 전류보다 커야 합니다."))
            end
        end
        return new(currents, voltages, positive_electrical_parameter(threshold_V, :threshold_V), off_S,
            positive_electrical_parameter(miller_resistance_Ohm, :miller_resistance_Ohm),
            ee_nonnegative_parameter(turn_on_delay_s, :turn_on_delay_s),
            positive_electrical_parameter(rise_time_s, :rise_time_s),
            ee_nonnegative_parameter(turn_off_delay_s, :turn_off_delay_s),
            positive_electrical_parameter(fall_time_s, :fall_time_s),
            positive_electrical_parameter(measurement_voltage_V, :measurement_voltage_V))
    end
end

port_domains(::EventIGBT) = (Electrical, Electrical, Electrical)
component_internals(::EventIGBT) = 1
component_guards(::EventIGBT) = 2
guard_directions(::EventIGBT) = (1, 1)
crosses_from_rest(::EventIGBT) = true
rechecks_after_event(::EventIGBT) = true
initial_mode(::EventIGBT) = EE_IGBT_OFF
is_linear(::EventIGBT) = false

# 적분기와 함께 되돌릴 수 있도록 전환 시각과 전압을 회로의 상태에 둔다. 사건 사이에는 일정하다.
component_states(::EventIGBT) = 2
initial_states(::EventIGBT) = [0.0, 0.0]

@inline function state_derivatives!(dx, ::EventIGBT, view, point, mode)
    dx[view.states[1]] = 0.0
    dx[view.states[2]] = 0.0
    return nothing
end

# 전류표의 현재 구간에 맞춘 v = b + R i. 표 바깥은 끝 구간을 직선으로 잇는다.
@inline function ee_event_igbt_segment(component, current_A)
    currents = component.current_A
    voltages = component.voltage_V
    i = clamp(searchsortedlast(currents, current_A), 1, length(currents) - 1)
    slope_Ohm = (voltages[i + 1] - voltages[i]) / (currents[i + 1] - currents[i])
    intercept_V = voltages[i] - slope_Ohm * currents[i]
    return intercept_V, slope_Ohm
end

@inline function ee_event_igbt_ramp_V_s(component, mode)
    if mode == EE_IGBT_TURN_ON
        return -component.measurement_voltage_V / component.rise_time_s
    end
    return component.measurement_voltage_V / component.fall_time_s
end

@inline function evaluate!(residual, jacobian, component::EventIGBT, view, point, mode)
    if mode == EE_IGBT_OFF || mode == EE_IGBT_WAIT_ON
        voltage_V = 0.0
        resistance_Ohm = 1 / component.off_conductance_S
    elseif mode == EE_IGBT_ON || mode == EE_IGBT_WAIT_OFF
        voltage_V, resistance_Ohm = ee_event_igbt_segment(component, internal(point, view, 1))
    else
        elapsed_s = point.t - state(point, view, 1)
        voltage_V = state(point, view, 2) + ee_event_igbt_ramp_V_s(component, mode) * elapsed_s
        resistance_Ohm = mode == EE_IGBT_TURN_ON ? component.miller_resistance_Ohm : 0.0
    end
    ee_stamp_voltage_branch!(residual, jacobian, view, point, 2, 3, 1, voltage_V, resistance_Ohm)
    return nothing
end

@inline function time_derivative!(rate, component::EventIGBT, view, point, mode)
    if mode == EE_IGBT_TURN_ON || mode == EE_IGBT_TURN_OFF
        add_equation!(rate, view, 1, -ee_event_igbt_ramp_V_s(component, mode))
    end
    return nothing
end

# 첫째 감시는 게이트 전압, 둘째 감시는 지연 종료나 다음 전압·전류 특성과의 교점이다.
@inline function guards!(values, component::EventIGBT, view, point, mode)
    gate_V = across(point, view, 1) - across(point, view, 3)
    voltage_V = across(point, view, 2) - across(point, view, 3)
    current_A = internal(point, view, 1)
    margin_V = gate_V - component.threshold_V
    command = -1.0
    boundary = -1.0
    if mode == EE_IGBT_OFF
        command = min(margin_V, voltage_V)
    elseif mode == EE_IGBT_WAIT_ON
        boundary = point.t - (state(point, view, 1) + component.turn_on_delay_s)
    elseif mode == EE_IGBT_TURN_ON
        intercept_V, slope_Ohm = ee_event_igbt_segment(component, current_A)
        boundary = intercept_V + slope_Ohm * current_A - voltage_V
    elseif mode == EE_IGBT_ON
        command = threshold_guard(margin_V, true)
        boundary = -current_A
    elseif mode == EE_IGBT_WAIT_OFF
        boundary = point.t - (state(point, view, 1) + component.turn_off_delay_s)
    else
        boundary = component.off_conductance_S * voltage_V - current_A
    end
    values[view.guards[1]] = command
    values[view.guards[2]] = boundary
    return nothing
end

function next_mode(component::EventIGBT, mode, guard, view, point)
    if mode == EE_IGBT_OFF
        if iszero(point.t)
            return EE_IGBT_ON
        end
        return iszero(component.turn_on_delay_s) ? EE_IGBT_TURN_ON : EE_IGBT_WAIT_ON
    elseif mode == EE_IGBT_WAIT_ON
        return EE_IGBT_TURN_ON
    elseif mode == EE_IGBT_TURN_ON
        return EE_IGBT_ON
    elseif mode == EE_IGBT_ON
        if guard == 2
            return EE_IGBT_OFF
        end
        return iszero(component.turn_off_delay_s) ? EE_IGBT_TURN_OFF : EE_IGBT_WAIT_OFF
    elseif mode == EE_IGBT_WAIT_OFF
        return EE_IGBT_TURN_OFF
    end
    return EE_IGBT_OFF
end

function save_transition_state!(component::EventIGBT, mode, view, point)
    if mode == EE_IGBT_WAIT_ON || mode == EE_IGBT_WAIT_OFF
        point.x[view.states[1]] = point.t
    elseif mode == EE_IGBT_TURN_ON || mode == EE_IGBT_TURN_OFF
        # 켤 때 밀러 저항을 넣는 순간에도 단자 전압이 이어지도록 시작 전압에서 R i를 뺀다.
        initial_V = across(point, view, 2) - across(point, view, 3)
        if mode == EE_IGBT_TURN_ON
            initial_V -= component.miller_resistance_Ohm * internal(point, view, 1)
        end
        point.x[view.states[1]] = point.t
        point.x[view.states[2]] = initial_V
    end
    return nothing
end
