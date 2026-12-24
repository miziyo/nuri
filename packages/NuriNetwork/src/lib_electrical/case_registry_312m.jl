# 작업 312m 블록의 케이스 파일 등록.

register_network_component!("ac_cable_three_phase", ACCableThreePhase,
    (; length_km=:length_km, conductor_gmr_m=:conductor_gmr_m, sheath_radius_m=:sheath_radius_m,
        outer_radius_m=:outer_radius_m, spacing_m=:spacing_m, formation=:formation,
        conductor_resistance_Ohm_km=:conductor_resistance_Ohm_km, sheath_resistance_Ohm_km=:sheath_resistance_Ohm_km,
        insulation_permittivity=:insulation_permittivity, return_permittivity=:return_permittivity,
        return_parameterization=:return_parameterization, frequency_Hz=:frequency_Hz,
        earth_resistivity_Ohm_m=:earth_resistivity_Ohm_m, return_distance_m=:return_distance_m,
        return_resistance_Ohm_km=:return_resistance_Ohm_km,
        parasitic_series_resistance_Ohm=:parasitic_series_resistance_Ohm);
    symbol_keywords=(:formation, :return_parameterization))
