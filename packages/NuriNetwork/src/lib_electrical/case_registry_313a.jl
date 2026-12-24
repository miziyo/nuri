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
