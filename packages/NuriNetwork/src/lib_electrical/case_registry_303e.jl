# 작업 303e 신호형 센서를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("ps_sensor", PSSensor,
    (; output_type=:output_type, A=:gain, B=:offset, Ymax=:maximum_output, Ymin=:minimum_output);
    symbol_keywords=(:output_type,))
const EE_MEMS_KEYS = (V0=:zero_output_V, Vmax=:maximum_output_V, Vmin=:minimum_output_V, bandwidth=:bandwidth_Hz)
register_network_component!("gyro", Gyro,
    (; EE_MEMS_KEYS..., sensitivity=:sensitivity_mV_s_deg, dynamics=:dynamics, initial_rate=:initial_rate_rad_s,
        limit_before_lag=:limit_before_lag))
register_network_component!("accelerometer", Accelerometer,
    (; EE_MEMS_KEYS..., sensitivity=:sensitivity_mV_gee, initial_acceleration=:initial_acceleration_m_s2,
        initial_velocity=:initial_velocity_m_s, limit_before_lag=:limit_before_lag,
        differentiator_time_constant=:differentiator_time_constant_s))
register_network_component!("proximity_sensor", ProximitySensor,
    (; R=:radial_offsets_m, Z=:sensing_distances_m, normally_open=:normally_open, R_closed=:closed_resistance_Ohm,
        G_open=:open_conductance_S))
