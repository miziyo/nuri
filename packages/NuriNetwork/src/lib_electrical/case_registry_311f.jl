# 작업 311f Converter (Three-Phase), Rectifier (Three-Phase)를 케이스 파일 (CLI) 부품 type으로 등록한다.
# 키는 생성자 키워드와 같다.

const EE_CONVERTER_THREE_PHASE_KEYS = (:protection_diode, EE_CHOPPER_KEYS...)

register_network_component!("converter_three_phase", ConverterThreePhase,
    NamedTuple{EE_CONVERTER_THREE_PHASE_KEYS}(EE_CONVERTER_THREE_PHASE_KEYS);
    symbol_keywords=(:switching_device, :snubber))

register_network_component!("rectifier_three_phase", RectifierThreePhase,
    (; forward_voltage_V=:forward_voltage_V, on_resistance_Ohm=:on_resistance_Ohm,
    off_conductance_S=:off_conductance_S))
