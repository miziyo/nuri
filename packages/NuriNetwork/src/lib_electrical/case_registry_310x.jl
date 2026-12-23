# 작업 310x Passive Harmonic Filter (Three-Phase)를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_PASSIVE_HARMONIC_FILTER_KEYS = (:rated_reactive_power_var, :rated_voltage_V, :frequency_Hz, :quality_factor,
    :filter_type, :connection, :tuned_order, :tuned_order_1, :tuned_order_2, :tuned_reactance)

register_network_component!("passive_harmonic_filter_three_phase", PassiveHarmonicFilterThreePhase,
    NamedTuple{EE_PASSIVE_HARMONIC_FILTER_KEYS}(EE_PASSIVE_HARMONIC_FILTER_KEYS);
    symbol_keywords=(:filter_type, :connection))
