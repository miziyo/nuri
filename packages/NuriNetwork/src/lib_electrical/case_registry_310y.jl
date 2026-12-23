# 작업 310y Wind Turbine (Mechanical)을 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_WIND_TURBINE_KEYS = (:radius_m, :pitch_angles_deg, :tip_speed_ratios, :power_coefficients,
    :wind_speed_threshold_m_s, :speed_threshold_rad_s, :air_density_kg_m3, :include_inertia, :inertia_kg_m2,
    :damping_N_m_s_rad, :initial_speed_rad_s, :torque_smoothing)

register_network_component!("wind_turbine_mechanical", WindTurbineMechanical,
    NamedTuple{EE_WIND_TURBINE_KEYS}(EE_WIND_TURBINE_KEYS); symbol_keywords=(:torque_smoothing,))
