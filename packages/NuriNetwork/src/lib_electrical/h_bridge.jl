# 작업 311x: H-Bridge (Simscape Electrical, Semiconductors & Converters/Converters).
#
# 식 출처: MathWorks 문서 (hbridge)와 PC Simscape (R2026a) 측정 (benchmarks/matlab/lib_electrical_311x_probe.m).
# 문서에 없는 환류 경로 저항, 막힘 규칙, 제동 저항은 PC가 출력 전압·전류 기록으로 찾았다.

const EE_H_BRIDGE_FREEWHEELING = (:one_switch_one_diode, :two_diodes, :two_switches_one_diode)

"""
    HBridge(; simulation=:pwm, freewheeling=:one_switch_one_diode, regenerative_braking=:rev_and_current,
            output_voltage_V=12, on_resistance_Ohm=0.1, diode_on_resistance_Ohm=0.05, off_conductance_S=1e-6,
            enable_threshold_V=2.5, pwm_amplitude_V=5, reverse_threshold_V=2.5, brake_threshold_V=2.5)

Simscape Electrical H-Bridge (내부 전원, 열 포트 없음)다. 포트 (PWM, REF, REV, BRK, +, −). 제어 포트는 전류를 끌지 않는다.
i는 +에서 부하로 나가는 전류, v = v₊ − v₋, s = −1 (v_REV − v_REF > 문턱) 또는 +1이다.

- 제동 (v_BRK − v_REF > 문턱, 모든 모드에 앞섬): v = −R_b i, R_b = R_on/2 + (R_on/2 ∥ R_d).
- `:pwm`, 켜짐 (v_PWM − v_REF > 문턱): v = s V_m − R_on i.
- `:pwm`, 꺼짐 (환류): `:one_switch_one_diode`는 v = −(R_on/2 + R_d) i, `:two_switches_one_diode`는 v = −R_b i
  (둘 다 s i < 0이면 막혀 i = −G_off v). `:two_diodes`는 |v| > V_m이면 v = −V_m sign(i) − 2 R_d i, 그 안은 막힘.
- `:averaged` (Smoothed): v = s D V_m − R i, D = (v_PWM − v_REF)/A_PWM (위로만 1에서 자름). R = R_on이고,
  `regenerative_braking=:rev_and_current`이면 s i < 0일 때 R = 1/G_off다 (`:always`면 늘 R_on).

Unsmoothed 평균 모드, 외부 전원, 열 포트는 없다.
"""
struct HBridge <: Component
    averaged::Bool
    freewheeling::Symbol
    regenerative_always::Bool
    output_voltage_V::Float64
    on_resistance_Ohm::Float64
    diode_on_resistance_Ohm::Float64
    off_conductance_S::Float64
    enable_threshold_V::Float64
    pwm_amplitude_V::Float64
    reverse_threshold_V::Float64
    brake_threshold_V::Float64
end

function HBridge(; simulation=:pwm, freewheeling=:one_switch_one_diode, regenerative_braking=:rev_and_current,
        output_voltage_V=12, on_resistance_Ohm=0.1, diode_on_resistance_Ohm=0.05, off_conductance_S=1e-6,
        enable_threshold_V=2.5, pwm_amplitude_V=5, reverse_threshold_V=2.5, brake_threshold_V=2.5)
    if simulation ∉ (:pwm, :averaged)
        throw(ArgumentError("simulation must be :pwm or :averaged"))
    end
    if freewheeling ∉ EE_H_BRIDGE_FREEWHEELING
        throw(ArgumentError("freewheeling must be :one_switch_one_diode, :two_diodes or :two_switches_one_diode"))
    end
    if regenerative_braking ∉ (:rev_and_current, :always)
        throw(ArgumentError("regenerative_braking must be :rev_and_current or :always"))
    end
    return HBridge(simulation === :averaged, freewheeling, regenerative_braking === :always,
        ee_positive_parameter(output_voltage_V, :output_voltage_V), ee_positive_parameter(on_resistance_Ohm, :on_resistance_Ohm),
        ee_positive_parameter(diode_on_resistance_Ohm, :diode_on_resistance_Ohm),
        ee_positive_parameter(off_conductance_S, :off_conductance_S),
        finite_electrical_parameter(enable_threshold_V, :enable_threshold_V),
        ee_positive_parameter(pwm_amplitude_V, :pwm_amplitude_V),
        finite_electrical_parameter(reverse_threshold_V, :reverse_threshold_V),
        finite_electrical_parameter(brake_threshold_V, :brake_threshold_V))
end

port_domains(::HBridge) = ntuple(_ -> Electrical, 6)
is_linear(::HBridge) = false
# 모드 비트: 1 = PWM 켜짐, 2 = 역방향, 4 = 제동. 평균 모드에서는 PWM 비트를 쓰지 않는다.
component_guards(::HBridge) = 3
guard_directions(::HBridge) = (1, 1, 1)
crosses_from_rest(::HBridge) = true
next_mode(::HBridge, mode, guard) = xor(mode, 1 << (guard - 1))

@inline ee_h_bridge_control(view, point, port) = across(point, view, port) - across(point, view, 2)

@inline function guards!(values, component::HBridge, view, point, mode)
    values[view.guards[1]] =
        threshold_guard(ee_h_bridge_control(view, point, 1) - component.enable_threshold_V, (mode & 1) != 0)
    values[view.guards[2]] =
        threshold_guard(ee_h_bridge_control(view, point, 3) - component.reverse_threshold_V, (mode & 2) != 0)
    values[view.guards[3]] =
        threshold_guard(ee_h_bridge_control(view, point, 4) - component.brake_threshold_V, (mode & 4) != 0)
    return nothing
end

function settled_mode(component::HBridge, view, point, mode)
    enabled = ee_h_bridge_control(view, point, 1) > component.enable_threshold_V
    reverse = ee_h_bridge_control(view, point, 3) > component.reverse_threshold_V
    brake = ee_h_bridge_control(view, point, 4) > component.brake_threshold_V
    return Int(enabled) + 2Int(reverse) + 4Int(brake)
end

# 제동 저항 R_b = R_on/2 + (R_on/2 ∥ R_d).
function h_bridge_brake_resistance_Ohm(component::HBridge)
    half = component.on_resistance_Ohm / 2
    return half + half * component.diode_on_resistance_Ohm / (half + component.diode_on_resistance_Ohm)
end

"""
    h_bridge_branch(component, mode, duty_V, voltage_V)

출력 v [V]에서 +로 들어가는 전류 (= −i) [A]의 (컨덕턴스, 오프셋)이다: 전류 = G v + 오프셋.
`duty_V`는 v_PWM − v_REF다 (평균 모드에서만 씀).
"""
function h_bridge_branch(component::HBridge, mode, duty_V, voltage_V)
    sign_value = (mode & 2) == 2 ? -1.0 : 1.0
    if (mode & 4) == 4
        return 1 / h_bridge_brake_resistance_Ohm(component), 0.0
    end
    off_S = component.off_conductance_S
    if component.averaged
        emf_V = sign_value * min(duty_V / component.pwm_amplitude_V, 1.0) * component.output_voltage_V
        # 부하 전류 i = (E − v)/R. s i < 0이면 (회생 막힘) R = 1/G_off.
        blocked = sign_value * (emf_V - voltage_V) < 0 && !component.regenerative_always
        conductance_S = blocked ? off_S : 1 / component.on_resistance_Ohm
        return conductance_S, -conductance_S * emf_V
    end
    if (mode & 1) == 1
        conductance_S = 1 / component.on_resistance_Ohm
        return conductance_S, -conductance_S * sign_value * component.output_voltage_V
    end
    if component.freewheeling === :two_diodes
        limit_V = component.output_voltage_V
        diode_S = 1 / (2 * component.diode_on_resistance_Ohm)
        if voltage_V > limit_V
            return diode_S, off_S * limit_V - diode_S * limit_V
        elseif voltage_V < -limit_V
            return diode_S, diode_S * limit_V - off_S * limit_V
        end
        return off_S, 0.0
    end
    resistance_Ohm = component.freewheeling === :one_switch_one_diode ?
        component.on_resistance_Ohm / 2 + component.diode_on_resistance_Ohm : h_bridge_brake_resistance_Ohm(component)
    # 환류 전류 i = −v/R는 s i > 0 (s v < 0)일 때만 흐른다.
    return sign_value * voltage_V < 0 ? 1 / resistance_Ohm : off_S, 0.0
end

@inline function evaluate!(residual, jacobian, component::HBridge, view, point, mode)
    voltage_V = across(point, view, 5) - across(point, view, 6)
    conductance_S, offset_A = h_bridge_branch(component, mode, ee_h_bridge_control(view, point, 1), voltage_V)
    ee_stamp_branch!(residual, jacobian, view, point, 5, 6, conductance_S, offset_A)
    if component.averaged && (mode & 4) == 0
        # 오프셋 −G E의 PWM 포트 전압 편미분 (D < 1일 때).
        duty_V = ee_h_bridge_control(view, point, 1)
        if duty_V < component.pwm_amplitude_V
            sign_value = (mode & 2) == 2 ? -1.0 : 1.0
            gain = -conductance_S * sign_value * component.output_voltage_V / component.pwm_amplitude_V
            positive, negative = port_node(view, 5), port_node(view, 6)
            control, reference = port_node(view, 1), port_node(view, 2)
            add_jacobian!(jacobian, positive, control, gain)
            add_jacobian!(jacobian, positive, reference, -gain)
            add_jacobian!(jacobian, negative, control, -gain)
            add_jacobian!(jacobian, negative, reference, gain)
        end
    end
    return nothing
end
