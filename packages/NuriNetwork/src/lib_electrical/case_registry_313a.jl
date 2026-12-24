# 작업 313a: Generic Rotary·Linear Actuator 케이스 파일 등록.
register_network_component!("generic_rotary_actuator", GenericRotaryActuator,
    (; rated_voltage_V=:rated_voltage_V, speeds_rad_s=:speeds_rad_s, torques_N_m=:torques_N_m,
        efficiency_percent=:efficiency_percent, efficiency_speed_rad_s=:efficiency_speed_rad_s,
        base_power_W=:base_power_W, inertia_kg_m2=:inertia_kg_m2, damping_N_m_s_rad=:damping_N_m_s_rad,
        current_model=:current_model, initial_speed_rad_s=:initial_speed_rad_s);
    symbol_keywords=(:current_model,))
register_network_component!("generic_linear_actuator", GenericLinearActuator,
    (; rated_voltage_V=:rated_voltage_V, speeds_m_s=:speeds_m_s, forces_N=:forces_N,
        efficiency_percent=:efficiency_percent, efficiency_speed_m_s=:efficiency_speed_m_s, base_power_W=:base_power_W,
        mass_kg=:mass_kg, damping_N_s_m=:damping_N_s_m, current_model=:current_model,
        initial_speed_m_s=:initial_speed_m_s);
    symbol_keywords=(:current_model,))

# 작업 313a: Piezo Linear·Rotary Actuator 케이스 파일 등록.
register_network_component!("piezo_linear_actuator", PiezoLinearActuator,
    (; resonance_frequency_Hz=:resonance_frequency_Hz, rated_voltage_V=:rated_voltage_V, rated_force_N=:rated_force_N,
        rated_speed_m_s=:rated_speed_m_s, max_speed_m_s=:max_speed_m_s, max_force_N=:max_force_N,
        quality_factor=:quality_factor, capacitance_F=:capacitance_F, mass_kg=:mass_kg,
        holding_force_N=:holding_force_N, coulomb_force_N=:coulomb_force_N, viscous_N_s_m=:viscous_N_s_m,
        stribeck_s_m=:stribeck_s_m, threshold_speed_m_s=:threshold_speed_m_s, initial_speed_m_s=:initial_speed_m_s))
register_network_component!("piezo_rotary_actuator", PiezoRotaryActuator,
    (; resonance_frequency_Hz=:resonance_frequency_Hz, rated_voltage_V=:rated_voltage_V,
        rated_torque_N_m=:rated_torque_N_m, rated_speed_rad_s=:rated_speed_rad_s, max_speed_rad_s=:max_speed_rad_s,
        max_torque_N_m=:max_torque_N_m, quality_factor=:quality_factor, capacitance_F=:capacitance_F,
        inertia_kg_m2=:inertia_kg_m2, holding_torque_N_m=:holding_torque_N_m, coulomb_torque_N_m=:coulomb_torque_N_m,
        viscous_N_m_s_rad=:viscous_N_m_s_rad, stribeck_s_rad=:stribeck_s_rad,
        threshold_speed_rad_s=:threshold_speed_rad_s, initial_speed_rad_s=:initial_speed_rad_s))
