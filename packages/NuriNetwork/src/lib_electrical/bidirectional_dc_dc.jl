# 작업 311h: Bidirectional DC-DC Converter.
#
# 식 출처는 MathWorks 문서 (bidirectionaldcdcconverter)다. 문서는 비절연형 (스위치 2개), 절연형 (6개, 고주파 변압기),
# 이중 능동 브리지 (8개)라고만 쓰고 회로는 그림으로만 보여 준다. 비절연형과 이중 능동 브리지를 표준 회로로 둔다
# (docs/tasks/311h-bidirectional-dc-dc.md). 절연형 (6스위치)은 회로를 알 수 없어 없다.

"""
    BidirectionalDCDCConverter(; modeling=:nonisolated, switching_device=:ideal, protection_diode=true,
                               on_resistance_Ohm=1e-3, off_conductance_S=1e-5, threshold_V=6, forward_voltage_V=0.8,
                               gate_trigger_voltage_V=1, gate_turn_off_voltage_V=-1, holding_current_A=1,
                               diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3,
                               diode_off_conductance_S=1e-5, inductance_H=1e-6, inductor_resistance_Ohm=0,
                               capacitance_1_F=1e-7, capacitor_1_esr_Ohm=1e-6, capacitance_2_F=1e-7,
                               capacitor_2_esr_Ohm=1e-6, L1_H=0.03, L2_H=0.03, coupling=0.9, snubber=:none,
                               snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7)

Bidirectional DC-DC Converter다. 포트 (1+, 1−, 2+, 2−), 입력은 게이트 벡터 [V]다. C1은 1+ → 1−, C2는 2+ → 2−다.
- `:nonisolated` (게이트 2개): S1 1+ → a, S2 a → 1−, L a → 2+, 1−와 2−는 같은 마디. 1쪽이 고전압이다.
- `:dual_active_bridge` (게이트 8개): 1쪽 브리지 S1 1+ → a, S2 a → 1−, S3 1+ → b, S4 b → 1−. 변압기
  (`MutualInductor` L₁, L₂, k) 1차 a → b, 2차 c → d. 2쪽 브리지 S5 2+ → c, S6 c → 2−, S7 2+ → d, S8 d → 2−.
  두 쪽은 전기적으로 떨어져 있다. 직렬 L은 쓰지 않는다 (변압기 누설 인덕턴스가 그 역할).
`protection_diode`면 모든 스위치에 역병렬 다이오드를 붙인다. 스위칭 소자 선택지는 `BuckConverter`와 같다.
"""
function BidirectionalDCDCConverter(; modeling=:nonisolated, switching_device=:ideal, protection_diode=true,
                                    on_resistance_Ohm=1e-3, off_conductance_S=1e-5, threshold_V=6,
                                    forward_voltage_V=0.8, gate_trigger_voltage_V=1, gate_turn_off_voltage_V=-1,
                                    holding_current_A=1, diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3,
                                    diode_off_conductance_S=1e-5, inductance_H=1e-6, inductor_resistance_Ohm=0,
                                    capacitance_1_F=1e-7, capacitor_1_esr_Ohm=1e-6, capacitance_2_F=1e-7,
                                    capacitor_2_esr_Ohm=1e-6, L1_H=0.03, L2_H=0.03, coupling=0.9, snubber=:none,
                                    snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7)
    settings = converter_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V,
        forward_voltage_V, gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
        diode_on_resistance_Ohm, diode_off_conductance_S, inductance_H, inductor_resistance_Ohm,
        capacitance_F=capacitance_1_F, capacitor_esr_Ohm=capacitor_1_esr_Ohm, snubber, snubber_resistance_Ohm,
        snubber_capacitance_F, initial_inductor_current_A=0, initial_capacitor_voltage_V=0)
    ee_positive_parameter(capacitance_2_F, :capacitance_2_F)
    ee_nonnegative_parameter(capacitor_2_esr_Ohm, :capacitor_2_esr_Ohm)
    capacitor_1 = Capacitor(; capacitance_F=capacitance_1_F, series_resistance_Ohm=capacitor_1_esr_Ohm)
    capacitor_2 = Capacitor(; capacitance_F=capacitance_2_F, series_resistance_Ohm=capacitor_2_esr_Ohm)
    parts = Tuple{String, Component, Tuple}[("capacitor_1", capacitor_1, (1, 2))]
    if modeling === :nonisolated
        push_converter_switch!(parts, settings, "switch_1", 1, "a", protection_diode)
        push_converter_switch!(parts, settings, "switch_2", "a", 2, protection_diode)
        inductor = Inductor(; inductance_H, series_resistance_Ohm=inductor_resistance_Ohm, parallel_conductance_S=0)
        push!(parts, ("inductor", inductor, ("a", 3)))
        push!(parts, ("common", ElectricalShort(), (2, 4)))
    elseif modeling === :dual_active_bridge
        transformer = MutualInductor(; L1_H, L2_H, coupling)
        push_converter_switch!(parts, settings, "switch_1", 1, "a", protection_diode)
        push_converter_switch!(parts, settings, "switch_2", "a", 2, protection_diode)
        push_converter_switch!(parts, settings, "switch_3", 1, "b", protection_diode)
        push_converter_switch!(parts, settings, "switch_4", "b", 2, protection_diode)
        push_converter_switch!(parts, settings, "switch_5", 3, "c", protection_diode)
        push_converter_switch!(parts, settings, "switch_6", "c", 4, protection_diode)
        push_converter_switch!(parts, settings, "switch_7", 3, "d", protection_diode)
        push_converter_switch!(parts, settings, "switch_8", "d", 4, protection_diode)
        push!(parts, ("transformer", transformer, ("a", "b", "c", "d")))
    else
        throw(ArgumentError("modeling must be :nonisolated or :dual_active_bridge"))
    end
    push!(parts, ("capacitor_2", capacitor_2, (3, 4)))
    return DCDCConverter(:bidirectional_dc_dc, modeling, parts)
end
