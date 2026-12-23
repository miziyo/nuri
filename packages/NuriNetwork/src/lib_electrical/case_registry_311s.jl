# 작업 311s Zigzag-Delta-Wye Transformer를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_ZIGZAG_KEYS = (:rated_power_VA, :rated_frequency_Hz, :primary_voltage_V, :interconnects, :secondary,
    :delta_connection, :delta_voltage_V, :wye_voltage_V, :phase_shift_deg, :primary_resistance_pu, :delta_resistance_pu,
    :wye_resistance_pu, :leakage, :primary_leakage_pu, :delta_leakage_pu, :wye_leakage_pu, :magnetizing_resistance,
    :magnetizing_resistance_pu, :magnetizing_reactance, :magnetizing_reactance_pu)

register_network_component!("zigzag_delta_wye_transformer", ZigzagDeltaWyeTransformer,
    NamedTuple{EE_ZIGZAG_KEYS}(EE_ZIGZAG_KEYS); symbol_keywords=(:interconnects, :secondary, :delta_connection))
