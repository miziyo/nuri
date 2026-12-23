# 작업 311e: One-Quadrant Chopper, Two-Quadrant Chopper, Four-Quadrant Chopper.
#
# 식 출처는 MathWorks 문서 (onequadrantchopper, twoquadrantchopper, fourquadrantchopper)다. 문서는 회로를 그림으로만
# 보여 준다. 그래서 연결은 교과서의 표준 초퍼 회로로 둔다 (docs/tasks/311e-choppers.md). 필터 L·C는 없다.
# 스위치·다이오드·스너버는 311d의 `push_converter_switch!`, `converter_settings`를 쓴다.

# 초퍼 설정. 필터 값은 쓰지 않으므로 311d 기본값을 넘긴다.
function chopper_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V, forward_voltage_V,
                          gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
                          diode_on_resistance_Ohm, diode_off_conductance_S, snubber, snubber_resistance_Ohm,
                          snubber_capacitance_F)
    return converter_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V, forward_voltage_V,
        gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
        diode_on_resistance_Ohm, diode_off_conductance_S, inductance_H=1e-6, inductor_resistance_Ohm=0,
        capacitance_F=1e-7, capacitor_esr_Ohm=1e-6, snubber, snubber_resistance_Ohm, snubber_capacitance_F,
        initial_inductor_current_A=0, initial_capacitor_voltage_V=0)
end

"""
    OneQuadrantChopper(; chopper_type=:class_a, switching_device=:ideal, on_resistance_Ohm=1e-3,
                       off_conductance_S=1e-5, threshold_V=6, forward_voltage_V=0.8, gate_trigger_voltage_V=1,
                       gate_turn_off_voltage_V=-1, holding_current_A=1, diode_forward_voltage_V=0.8,
                       diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-5, snubber=:none,
                       snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7)

One-Quadrant Chopper다. 포트 (1+, 1−, 2+, 2−), 1−와 2−는 같은 마디다. 입력은 게이트 1개 [V]다.
- `:class_a` (1사분면): 스위치 1+ → 2+, 환류 다이오드 (애노드 2−, 캐소드 2+). v₂ ≥ 0, i₂ ≥ 0 (2+에서 나감).
- `:class_b` (2사분면): 스위치 2+ → 2−, 다이오드 (애노드 2+, 캐소드 1+). 2쪽 에너지를 1쪽으로 돌려보낸다.
스위칭 소자 선택지는 `BuckConverter`와 같다.
"""
function OneQuadrantChopper(; chopper_type=:class_a, switching_device=:ideal, on_resistance_Ohm=1e-3,
                            off_conductance_S=1e-5, threshold_V=6, forward_voltage_V=0.8, gate_trigger_voltage_V=1,
                            gate_turn_off_voltage_V=-1, holding_current_A=1, diode_forward_voltage_V=0.8,
                            diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-5, snubber=:none,
                            snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7)
    settings = chopper_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V,
        forward_voltage_V, gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
        diode_on_resistance_Ohm, diode_off_conductance_S, snubber, snubber_resistance_Ohm, snubber_capacitance_F)
    parts = Tuple{String, Component, Tuple}[]
    if chopper_type === :class_a
        push_converter_switch!(parts, settings, "switch", 1, 3, false)
        push!(parts, ("diode", settings.diode, (4, 3)))
    elseif chopper_type === :class_b
        push_converter_switch!(parts, settings, "switch", 3, 4, false)
        push!(parts, ("diode", settings.diode, (3, 1)))
    else
        throw(ArgumentError("chopper_type must be :class_a or :class_b"))
    end
    push!(parts, ("common", ElectricalShort(), (2, 4)))
    return DCDCConverter(:one_quadrant_chopper, chopper_type, parts)
end

"""
    TwoQuadrantChopper(; modeling=:first_second, protection_diode=true, kwargs...)

Two-Quadrant Chopper다. 포트 (1+, 1−, 2+, 2−), 입력은 게이트 (S1, S2) [V]다. 나머지 키워드는 `OneQuadrantChopper`와 같다.
- `:first_second` (1·2사분면, 반 브리지): S1 1+ → 2+, S2 2+ → 1−, 1−와 2−는 같은 마디. `protection_diode`면 두 스위치에
  역병렬 다이오드를 붙인다. i₂는 양·음, v₂ ≥ 0.
- `:first_fourth` (1·4사분면, 비대칭 브리지): S1 1+ → 2+, S2 2− → 1−, 다이오드 D1 (애노드 1−, 캐소드 2+),
  D2 (애노드 2−, 캐소드 1+). v₂는 양·음, i₂ ≥ 0.
"""
function TwoQuadrantChopper(; modeling=:first_second, protection_diode=true, switching_device=:ideal,
                            on_resistance_Ohm=1e-3, off_conductance_S=1e-5, threshold_V=6, forward_voltage_V=0.8,
                            gate_trigger_voltage_V=1, gate_turn_off_voltage_V=-1, holding_current_A=1,
                            diode_forward_voltage_V=0.8, diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-5,
                            snubber=:none, snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7)
    settings = chopper_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V,
        forward_voltage_V, gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
        diode_on_resistance_Ohm, diode_off_conductance_S, snubber, snubber_resistance_Ohm, snubber_capacitance_F)
    parts = Tuple{String, Component, Tuple}[]
    if modeling === :first_second
        push_converter_switch!(parts, settings, "switch_1", 1, 3, protection_diode)
        push_converter_switch!(parts, settings, "switch_2", 3, 2, protection_diode)
        push!(parts, ("common", ElectricalShort(), (2, 4)))
    elseif modeling === :first_fourth
        push_converter_switch!(parts, settings, "switch_1", 1, 3, false)
        push_converter_switch!(parts, settings, "switch_2", 4, 2, false)
        push!(parts, ("diode_1", settings.diode, (2, 3)))
        push!(parts, ("diode_2", settings.diode, (4, 1)))
    else
        throw(ArgumentError("modeling must be :first_second or :first_fourth"))
    end
    return DCDCConverter(:two_quadrant_chopper, modeling, parts)
end

"""
    FourQuadrantChopper(; protection_diode=true, kwargs...)

Four-Quadrant Chopper다 (전 브리지). 포트 (1+, 1−, 2+, 2−), 입력은 게이트 (S1, S2, S3, S4) [V]다.
팔 1: S1 1+ → 2+, S2 2+ → 1−. 팔 2: S3 1+ → 2−, S4 2− → 1−. `protection_diode`면 네 스위치에 역병렬 다이오드를 붙인다.
나머지 키워드는 `OneQuadrantChopper`와 같다.
"""
function FourQuadrantChopper(; protection_diode=true, switching_device=:ideal, on_resistance_Ohm=1e-3,
                             off_conductance_S=1e-5, threshold_V=6, forward_voltage_V=0.8, gate_trigger_voltage_V=1,
                             gate_turn_off_voltage_V=-1, holding_current_A=1, diode_forward_voltage_V=0.8,
                             diode_on_resistance_Ohm=1e-3, diode_off_conductance_S=1e-5, snubber=:none,
                             snubber_resistance_Ohm=0.1, snubber_capacitance_F=1e-7)
    settings = chopper_settings(; switching_device, on_resistance_Ohm, off_conductance_S, threshold_V,
        forward_voltage_V, gate_trigger_voltage_V, gate_turn_off_voltage_V, holding_current_A, diode_forward_voltage_V,
        diode_on_resistance_Ohm, diode_off_conductance_S, snubber, snubber_resistance_Ohm, snubber_capacitance_F)
    parts = Tuple{String, Component, Tuple}[]
    push_converter_switch!(parts, settings, "switch_1", 1, 3, protection_diode)
    push_converter_switch!(parts, settings, "switch_2", 3, 2, protection_diode)
    push_converter_switch!(parts, settings, "switch_3", 1, 4, protection_diode)
    push_converter_switch!(parts, settings, "switch_4", 4, 2, protection_diode)
    return DCDCConverter(:four_quadrant_chopper, :full_bridge, parts)
end
