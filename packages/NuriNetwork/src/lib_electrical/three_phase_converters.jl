# 작업 311f: Converter (Three-Phase), Rectifier (Three-Phase).
#
# 식 출처는 MathWorks 문서 (converterthreephase, rectifierthreephase)다. 둘 다 3상 브리지 (팔 3개, 팔마다 위·아래 소자)다.
# 포트는 펼친 꼴 (a, b, c, +, −)이다. 스위치·보호 다이오드·스너버는 311d의 `push_converter_switch!`를 쓴다.

"""
    ConverterThreePhase(; switching_device=:ideal, protection_diode=false, on_resistance_Ohm=1e-3,
                        off_conductance_S=1e-6, threshold_V=6, forward_voltage_V=0.8, gate_trigger_voltage_V=1,
                        gate_turn_off_voltage_V=-1, holding_current_A=1, diode_forward_voltage_V=0.8,
                        diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-5, snubber=:none,
                        snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7)

Converter (Three-Phase)다 (6펄스 브리지). 포트 (a, b, c, +, −), 입력은 게이트 6개 [V]이고 순서는
(G_a(H), G_a(L), G_b(H), G_b(L), G_c(H), G_c(L))다 (Six-Pulse Gate Multiplexer 출력 순서, Simscape로 확인).
상 k의 위 소자는 + → k, 아래 소자는 k → −다. `protection_diode`면 소자마다 역병렬 다이오드를 붙인다 (문서 기본 없음).
스위칭 소자 선택지는 `BuckConverter`와 같다.
"""
function ConverterThreePhase(; switching_device=:ideal, protection_diode=false, on_resistance_Ohm=1e-3,
                             off_conductance_S=1e-6, threshold_V=6, forward_voltage_V=0.8, gate_trigger_voltage_V=1,
                             gate_turn_off_voltage_V=-1, holding_current_A=1, diode_forward_voltage_V=0.8,
                             diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-5, snubber=:none,
                             snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7)
    settings = chopper_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V,
        forward_voltage_V, gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
        diode_on_resistance_Ohm, diode_off_conductance_S, snubber, snubber_resistance_Ohm, snubber_capacitance_F)
    parts = Tuple{String, Component, Tuple}[]
    phases = ("a", "b", "c")
    # 부품 순서가 입력 순서다: 상마다 위 소자, 아래 소자 (Six-Pulse Gate Multiplexer 순서 aH, aL, bH, bL, cH, cL).
    for (k, phase) in enumerate(phases)
        push_converter_switch!(parts, settings, "upper_$phase", 4, k, protection_diode)
        push_converter_switch!(parts, settings, "lower_$phase", k, 5, protection_diode)
    end
    return DCDCConverter(:converter_three_phase, :six_pulse, parts)
end

"""
    RectifierThreePhase(; forward_voltage_V=0.8, on_resistance_Ohm=1e-3, off_conductance_S=1e-5)

Rectifier (Three-Phase)다 (다이오드 브리지). 포트 (a, b, c, +, −). 상 k의 위 다이오드는 애노드 k, 캐소드 +이고
아래 다이오드는 애노드 −, 캐소드 k다. 다이오드는 동특성 없는 구간 선형 다이오드 (`PiecewiseLinearDiode`)다.
"""
function RectifierThreePhase(; forward_voltage_V=0.8, on_resistance_Ohm=1e-3, off_conductance_S=1e-5)
    diode = PiecewiseLinearDiode(; forward_voltage_V, on_resistance_Ohm, off_conductance_S)
    parts = Tuple{String, Component, Tuple}[]
    phases = ("a", "b", "c")
    for (k, phase) in enumerate(phases)
        push!(parts, ("upper_$phase", diode, (k, 4)))
        push!(parts, ("lower_$phase", diode, (5, k)))
    end
    return DCDCConverter(:rectifier_three_phase, :diode_bridge, parts)
end
