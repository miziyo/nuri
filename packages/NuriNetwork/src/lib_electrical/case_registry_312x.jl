# 작업 312x: N-Channel, P-Channel LDMOS FET 케이스 파일 등록.
const EE_LDMOS_CASE_KEYS = (; channel_beta_A_V2=:channel_beta_A_V2, channel_flatband_V=:channel_flatband_V,
    channel_gamma_sqrtV=:channel_gamma_sqrtV, channel_phi_V=:channel_phi_V, saturation_exponent=:saturation_exponent,
    drift_beta_A_V2=:drift_beta_A_V2, drift_flatband_V=:drift_flatband_V, drift_phi_V=:drift_phi_V,
    drift_theta_1_V=:drift_theta_1_V, gate_resistance_Ohm=:gate_resistance_Ohm,
    drain_resistance_Ohm=:drain_resistance_Ohm, source_resistance_Ohm=:source_resistance_Ohm,
    drift_resistance_Ohm=:drift_resistance_Ohm, channel_oxide_F=:channel_oxide_F, drift_oxide_F=:drift_oxide_F,
    gate_source_overlap_F=:gate_source_overlap_F, gate_drain_overlap_F=:gate_drain_overlap_F,
    diode_saturation_A=:diode_saturation_A, diode_emission=:diode_emission, diode_builtin_V=:diode_builtin_V,
    diode_junction_F=:diode_junction_F, diode_transit_s=:diode_transit_s, drift_parasitic_F=:drift_parasitic_F,
    measurement_temperature_K=:measurement_temperature_K, temperature_K=:temperature_K)
register_network_component!("n_channel_ldmos", NChannelLDMOS, EE_LDMOS_CASE_KEYS)
register_network_component!("p_channel_ldmos", PChannelLDMOS, EE_LDMOS_CASE_KEYS)
