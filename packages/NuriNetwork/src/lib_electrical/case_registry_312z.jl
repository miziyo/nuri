# 작업 312z: 단상 평균값 변환기, 간이 발전기, Hybrid Excitation PMSM 케이스 파일 등록.

register_network_component!("average_value_voltage_source_converter", AverageValueVoltageSourceConverter,
    (; input=:input, rated_frequency_Hz=:rated_frequency_Hz, initial_dc_current_A=:initial_dc_current_A,
        averaging_start_s=:averaging_start_s, window_samples=:window_samples);
    symbol_keywords=(:input,))
