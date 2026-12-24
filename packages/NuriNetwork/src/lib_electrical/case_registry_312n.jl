# 작업 312n 블록의 케이스 파일 등록.

register_network_component!("overhead_line_frequency_dependent", OverheadLineFrequencyDependent,
    (; length_km=:length_km, x_m=:x_m, heights_m=:heights_m, radius_m=:radius_m,
        conductor_resistivity_Ohm_m=:conductor_resistivity_Ohm_m, earth_resistivity_Ohm_m=:earth_resistivity_Ohm_m,
        segments=:segments, poles=:poles, lowest_pole_1_s=:lowest_pole_1_s, highest_pole_1_s=:highest_pole_1_s,
        parasitic_series_resistance_Ohm=:parasitic_series_resistance_Ohm))
