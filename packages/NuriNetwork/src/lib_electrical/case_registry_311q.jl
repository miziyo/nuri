# 작업 311q Three-Winding Transformer (Three-Phase)를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_THREE_WINDING_KEYS = (:rated_power_VA, :rated_frequency_Hz, :winding1, :primary_voltage_V, :winding2,
    :secondary_voltage_V, :winding3, :tertiary_voltage_V, :core, :primary_resistance_pu, :secondary_resistance_pu,
    :tertiary_resistance_pu, :leakage, :primary_leakage_pu, :secondary_leakage_pu, :tertiary_leakage_pu,
    :magnetizing_resistance, :magnetizing_resistance_pu, :magnetizing_reactance, :magnetizing_reactance_pu,
    :zero_sequence_reactance_pu, :saturation, :saturation_currents_pu, :saturation_fluxes_pu)

register_network_component!("three_winding_transformer_three_phase", ThreeWindingTransformerThreePhase,
    NamedTuple{EE_THREE_WINDING_KEYS}(EE_THREE_WINDING_KEYS); symbol_keywords=(:winding1, :winding2, :winding3, :core))
