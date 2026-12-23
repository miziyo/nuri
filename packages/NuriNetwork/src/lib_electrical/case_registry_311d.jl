# 작업 311d Buck·Boost·Buck-Boost Converter를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_DC_DC_CONVERTER_KEYS = (:modeling, :protection_diode, :switching_device, :on_resistance_Ohm,
    :off_conductance_S, :threshold_V, :forward_voltage_V, :gate_trigger_voltage_V, :gate_turn_off_voltage_V,
    :holding_current_A, :diode_forward_voltage_V, :diode_on_resistance_Ohm, :diode_off_conductance_S, :inductance_H,
    :inductor_resistance_Ohm, :capacitance_F, :capacitor_esr_Ohm, :snubber, :snubber_resistance_Ohm,
    :snubber_capacitance_F, :initial_inductor_current_A, :initial_capacitor_voltage_V)

const EE_DC_DC_CONVERTER_SYMBOLS = (:modeling, :switching_device, :snubber)

register_network_component!("buck_converter", BuckConverter,
    NamedTuple{EE_DC_DC_CONVERTER_KEYS}(EE_DC_DC_CONVERTER_KEYS);
    symbol_keywords=EE_DC_DC_CONVERTER_SYMBOLS)

register_network_component!("boost_converter", BoostConverter,
    NamedTuple{EE_DC_DC_CONVERTER_KEYS}(EE_DC_DC_CONVERTER_KEYS);
    symbol_keywords=EE_DC_DC_CONVERTER_SYMBOLS)

register_network_component!("buck_boost_converter", BuckBoostConverter,
    NamedTuple{EE_DC_DC_CONVERTER_KEYS}(EE_DC_DC_CONVERTER_KEYS);
    symbol_keywords=EE_DC_DC_CONVERTER_SYMBOLS)
