# 작업 312z: 단상 평균값 변환기, 간이 발전기, Hybrid Excitation PMSM 케이스 파일 등록.

register_network_component!("average_value_voltage_source_converter", AverageValueVoltageSourceConverter,
    (; input=:input, rated_frequency_Hz=:rated_frequency_Hz, initial_dc_current_A=:initial_dc_current_A,
        averaging_start_s=:averaging_start_s, window_samples=:window_samples);
    symbol_keywords=(:input,))

register_network_component!("simplified_generator", SimplifiedGenerator,
    (; rated_power_VA=:rated_power_VA, rated_frequency_Hz=:rated_frequency_Hz, line_voltage_V=:line_voltage_V,
        impedance=:impedance, short_circuit_power_VA=:short_circuit_power_VA, x_r_ratio=:x_r_ratio,
        resistance_Ohm=:resistance_Ohm, inductance_H=:inductance_H, efficiency=:efficiency, droop_gain=:droop_gain,
        droop_time_constant_s=:droop_time_constant_s, power_time_constant_s=:power_time_constant_s,
        inertia_kg_m2=:inertia_kg_m2, damping_N_m_s_rad=:damping_N_m_s_rad, initial_speed_rad_s=:initial_speed_rad_s,
        initial_angle_rad=:initial_angle_rad, initial_currents_A=:initial_currents_A, instrumented=:instrumented);
    symbol_keywords=(:impedance,))
