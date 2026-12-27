# 작업 312v, 312w: N-Channel IGBT 케이스 파일 등록 (표는 행마다 V_GE인 중첩 목록).
register_network_component!("n_channel_igbt", NChannelIGBT,
    (; rating_fit=:rating_fit, Ices_A=:Ices_A, Vces_V=:Vces_V, threshold_V=:threshold_V, Vce_sat_V=:Vce_sat_V, Ice_sat_A=:Ice_sat_A,
        Vge_sat_V=:Vge_sat_V, emission=:emission, early_voltage_V=:early_voltage_V, forward_beta=:forward_beta,
        collector_resistance_Ohm=:collector_resistance_Ohm, emitter_resistance_Ohm=:emitter_resistance_Ohm,
        gate_resistance_Ohm=:gate_resistance_Ohm, measurement_temperature_K=:measurement_temperature_K,
        temperature_K=:temperature_K, temperature_dependence=:temperature_dependence, Ices2_A=:Ices2_A,
        Vce_sat2_V=:Vce_sat2_V, second_temperature_K=:second_temperature_K, bandgap_eV=:bandgap_eV,
        saturation_exponent=:saturation_exponent, mobility_exponent=:mobility_exponent,
        capacitance_spec=:capacitance_spec, capacitance_series_Ohm=:capacitance_series_Ohm,
        Cies_F=:Cies_F, Cres_F=:Cres_F, Coes_F=:Coes_F, Cge_F=:Cge_F,
        Cgc_F=:Cgc_F, Cce_F=:Cce_F, transit_time_s=:transit_time_s, parameterization=:parameterization,
        table_gate_V=:table_gate_V, table_collector_V=:table_collector_V, table_current_A=:table_current_A,
        table_temperatures_K=:table_temperatures_K, table_transit_time_s=:table_transit_time_s,
        cap_collector_V=:cap_collector_V, cap_gate_V=:cap_gate_V, Cies_table_F=:Cies_table_F,
        Cres_table_F=:Cres_table_F, Coes_table_F=:Coes_table_F, Cge_table_F=:Cge_table_F, Cgc_table_F=:Cgc_table_F,
        Cce_table_F=:Cce_table_F, gate_collector_charge=:gate_collector_charge,
        oxide_capacitance_F=:oxide_capacitance_F, oxide_voltage_V=:oxide_voltage_V);
    symbol_keywords=(:rating_fit, :temperature_dependence, :capacitance_spec, :parameterization, :gate_collector_charge))

# 지연과 전압 전환 시간을 쓰는 비열식 소자다.
register_network_component!("event_igbt", EventIGBT,
    (; current_A=:current_A, voltage_V=:voltage_V, threshold_V=:threshold_V,
        off_conductance_S=:off_conductance_S, miller_resistance_Ohm=:miller_resistance_Ohm,
        turn_on_delay_s=:turn_on_delay_s, rise_time_s=:rise_time_s, turn_off_delay_s=:turn_off_delay_s,
        fall_time_s=:fall_time_s, measurement_voltage_V=:measurement_voltage_V))
