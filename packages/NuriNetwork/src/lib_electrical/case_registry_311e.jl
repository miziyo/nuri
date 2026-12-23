# 작업 311e One-/Two-/Four-Quadrant Chopper를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_CHOPPER_KEYS = (:switching_device, :on_resistance_Ohm, :off_conductance_S, :threshold_V, :forward_voltage_V,
    :gate_trigger_voltage_V, :gate_turn_off_voltage_V, :holding_current_A, :diode_forward_voltage_V,
    :diode_on_resistance_Ohm, :diode_off_conductance_S, :snubber, :snubber_resistance_Ohm, :snubber_capacitance_F)

const EE_ONE_QUADRANT_KEYS = (:chopper_type, EE_CHOPPER_KEYS...)
const EE_TWO_QUADRANT_KEYS = (:modeling, :protection_diode, EE_CHOPPER_KEYS...)
const EE_FOUR_QUADRANT_KEYS = (:protection_diode, EE_CHOPPER_KEYS...)

register_network_component!("one_quadrant_chopper", OneQuadrantChopper,
    NamedTuple{EE_ONE_QUADRANT_KEYS}(EE_ONE_QUADRANT_KEYS); symbol_keywords=(:chopper_type, :switching_device, :snubber))

register_network_component!("two_quadrant_chopper", TwoQuadrantChopper,
    NamedTuple{EE_TWO_QUADRANT_KEYS}(EE_TWO_QUADRANT_KEYS); symbol_keywords=(:modeling, :switching_device, :snubber))

register_network_component!("four_quadrant_chopper", FourQuadrantChopper,
    NamedTuple{EE_FOUR_QUADRANT_KEYS}(EE_FOUR_QUADRANT_KEYS); symbol_keywords=(:switching_device, :snubber))
