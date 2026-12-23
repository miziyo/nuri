# 작업 311g: Three-Level Converter (Three-Phase).
#
# 식 출처는 MathWorks 문서 (threelevelconverterthreephase, twelvepulsegatemultiplexer)다. 문서는 중성점 클램프 (NPC)
# 변환기, 팔마다 소자 4개와 역병렬 다이오드라고만 쓴다. 클램프 다이오드 연결과 팔 안 게이트 순서는 표준 NPC 회로로
# 가정한다 (docs/tasks/311g-three-level-converter.md).

"""
    ThreeLevelConverterThreePhase(; switching_device=:ideal, protection_diode=true, on_resistance_Ohm=1e-3,
                                  off_conductance_S=1e-6, threshold_V=6, forward_voltage_V=0.8,
                                  gate_trigger_voltage_V=1, gate_turn_off_voltage_V=-1, holding_current_A=1,
                                  diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3,
                                  diode_off_conductance_S=1e-5, snubber=:none, snubber_resistance_Ohm=0.1,
                                  snubber_capacitance_F=1e-7)

Three-Level Converter (Three-Phase)다 (NPC). 포트 (a, b, c, +, 0, −), 입력은 게이트 12개 [V]이고 순서는
(G_a(1), …, G_a(4), G_b(1), …, G_c(4))다. 상 k의 팔 (안쪽 마디 u, l):
- S1: + → u, S2: u → k, S3: k → l, S4: l → − (G(1)~G(4) 순서, 가정).
- 클램프 다이오드: 애노드 0, 캐소드 u와 애노드 l, 캐소드 0. 다이오드 값은 보호 다이오드와 같다.
`protection_diode`면 S1~S4에 역병렬 다이오드를 붙인다 (Simscape 블록은 항상 있음; `false`는 Nuri 확장). 출력 상 전압은 +, 0, − 세 준위다.
"""
function ThreeLevelConverterThreePhase(; switching_device=:ideal, protection_diode=true, on_resistance_Ohm=1e-3,
                                       off_conductance_S=1e-6, threshold_V=6, forward_voltage_V=0.8,
                                       gate_trigger_voltage_V=1, gate_turn_off_voltage_V=-1, holding_current_A=1,
                                       diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3,
                                       diode_off_conductance_S=1e-5, snubber=:none, snubber_resistance_Ohm=0.1,
                                       snubber_capacitance_F=1e-7)
    settings = chopper_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V,
        forward_voltage_V, gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
        diode_on_resistance_Ohm, diode_off_conductance_S, snubber, snubber_resistance_Ohm, snubber_capacitance_F)
    parts = Tuple{String, Component, Tuple}[]
    positive = 4
    neutral = 5
    negative = 6
    phases = ("a", "b", "c")
    # 부품 순서가 입력 순서다: 상마다 S1, S2, S3, S4. 클램프 다이오드는 입력이 없다.
    for (k, phase) in enumerate(phases)
        upper = "upper_$phase"
        lower = "lower_$phase"
        push_converter_switch!(parts, settings, "switch_$(phase)_1", positive, upper, protection_diode)
        push_converter_switch!(parts, settings, "switch_$(phase)_2", upper, k, protection_diode)
        push_converter_switch!(parts, settings, "switch_$(phase)_3", k, lower, protection_diode)
        push_converter_switch!(parts, settings, "switch_$(phase)_4", lower, negative, protection_diode)
        push!(parts, ("clamp_$(phase)_upper", settings.diode, (neutral, upper)))
        push!(parts, ("clamp_$(phase)_lower", settings.diode, (lower, neutral)))
    end
    return DCDCConverter(:three_level_converter, :neutral_point_clamped, parts)
end
