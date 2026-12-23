# 작업 311u Phase-Shifting Transformer를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_PHASE_SHIFTING_KEYS = (:pulses, :rated_power_VA, :rated_frequency_Hz, :primary_voltage_V,
    :primary_resistance_pu, :primary_leakage_pu, :secondary_resistance_pu, :secondary_leakage_pu,
    :magnetizing_resistance_pu, :magnetizing_reactance_pu)

register_network_component!("phase_shifting_transformer", PhaseShiftingTransformer,
    NamedTuple{EE_PHASE_SHIFTING_KEYS}(EE_PHASE_SHIFTING_KEYS))
