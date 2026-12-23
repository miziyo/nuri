# 작업 311r Earthing Transformer를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_EARTHING_KEYS = (:rated_power_VA, :rated_voltage_V, :rated_frequency_Hz, :units, :zero_sequence_resistance_pu,
    :zero_sequence_reactance_pu, :magnetizing_resistance_pu, :magnetizing_reactance_pu, :zero_sequence_resistance_Ohm,
    :zero_sequence_inductance_H, :magnetizing_resistance_Ohm, :magnetizing_inductance_H)

register_network_component!("earthing_transformer", EarthingTransformer, NamedTuple{EE_EARTHING_KEYS}(EE_EARTHING_KEYS);
    symbol_keywords=(:units,))
