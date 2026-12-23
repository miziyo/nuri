# 작업 311i AC-DC Converter (Three-Phase)를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_ACDC_KEYS = (:droop_V_per_A, :dc_dynamics, :dc_time_constant_s, :initial_dc_voltage_V, :rated_frequency_Hz,
    :minimum_ac_voltage_V, :ac_time_constant_s, :initial_ac_voltage_V, :initial_ac_angle_deg, :power_dynamics,
    :power_time_constant_s, :initial_power_W, :parasitic_conductance_S)

register_network_component!("ac_dc_converter_three_phase", ACDCConverterThreePhase,
    NamedTuple{EE_ACDC_KEYS}(EE_ACDC_KEYS); symbol_keywords=(:dc_dynamics, :power_dynamics))
