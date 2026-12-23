# 작업 310w Transmission Line (Three-Phase)를 케이스 파일 (CLI) 부품 type으로 등록한다. 케이스 키는 생성자 키워드와 같다.

const EE_TRANSMISSION_LINE_THREE_PHASE_KEYS = (:length_km, :parameterization, :resistance_Ohm_km,
    :mutual_resistance_Ohm_km, :inductance_mH_km, :mutual_inductance_mH_km, :line_line_capacitance_uF_km,
    :line_ground_capacitance_uF_km, :positive_resistance_Ohm_km, :zero_resistance_Ohm_km, :positive_inductance_mH_km,
    :zero_inductance_mH_km, :positive_capacitance_uF_km, :zero_capacitance_uF_km, :segments,
    :parasitic_series_resistance_Ohm, :parasitic_parallel_conductance_S, :shared_parasitic_resistance)

register_network_component!("transmission_line_three_phase", TransmissionLineThreePhase,
    NamedTuple{EE_TRANSMISSION_LINE_THREE_PHASE_KEYS}(EE_TRANSMISSION_LINE_THREE_PHASE_KEYS);
    symbol_keywords=(:parameterization,))
