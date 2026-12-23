# 작업 311h Bidirectional DC-DC Converter를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_BIDIRECTIONAL_KEYS = (:modeling, :protection_diode, EE_CHOPPER_KEYS..., :inductance_H,
    :inductor_resistance_Ohm, :capacitance_1_F, :capacitor_1_esr_Ohm, :capacitance_2_F, :capacitor_2_esr_Ohm, :L1_H,
    :L2_H, :coupling)

register_network_component!("bidirectional_dc_dc_converter", BidirectionalDCDCConverter,
    NamedTuple{EE_BIDIRECTIONAL_KEYS}(EE_BIDIRECTIONAL_KEYS); symbol_keywords=(:modeling, :switching_device, :snubber))
