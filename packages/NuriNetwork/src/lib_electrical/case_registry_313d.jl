# 작업 313d: FEM-Parameterized Linear·Rotary Actuator 케이스 파일 등록.
register_network_component!("fem_linear_actuator", FEMLinearActuator,
    (; parameterization=:parameterization, resistance_Ohm=:resistance_Ohm,
        magnetizing_resistance_Ohm=:magnetizing_resistance_Ohm, currents_A=:currents_A, positions_m=:positions_m,
        flux_current_derivative_Wb_A=:flux_current_derivative_Wb_A,
        flux_position_derivative_Wb_m=:flux_position_derivative_Wb_m, fluxes_Wb=:fluxes_Wb, forces_N=:forces_N,
        force_model=:force_model, interpolation=:interpolation, extrapolation=:extrapolation, mass_kg=:mass_kg,
        damping_N_s_m=:damping_N_s_m, stroke_m=:stroke_m, stop_stiffness_N_m=:stop_stiffness_N_m,
        stop_damping_N_s_m=:stop_damping_N_s_m, initial_current_A=:initial_current_A,
        initial_position_m=:initial_position_m, initial_speed_m_s=:initial_speed_m_s);
    symbol_keywords=(:parameterization, :force_model, :interpolation, :extrapolation))
register_network_component!("fem_rotary_actuator", FEMRotaryActuator,
    (; parameterization=:parameterization, resistance_Ohm=:resistance_Ohm,
        magnetizing_resistance_Ohm=:magnetizing_resistance_Ohm, currents_A=:currents_A, angles_rad=:angles_rad,
        flux_current_derivative_Wb_A=:flux_current_derivative_Wb_A,
        flux_angle_derivative_Wb_rad=:flux_angle_derivative_Wb_rad, fluxes_Wb=:fluxes_Wb, torques_N_m=:torques_N_m,
        force_model=:force_model, interpolation=:interpolation, extrapolation=:extrapolation, periodic=:periodic,
        inertia_kg_m2=:inertia_kg_m2, damping_N_m_s_rad=:damping_N_m_s_rad, initial_current_A=:initial_current_A,
        initial_angle_rad=:initial_angle_rad, initial_speed_rad_s=:initial_speed_rad_s);
    symbol_keywords=(:parameterization, :force_model, :interpolation, :extrapolation))

# 작업 313d: Motor & Drive (System Level) 케이스 파일 등록.
register_network_component!("motor_drive_system_level", MotorDriveSystemLevel,
    (; time_constant_s=:time_constant_s, limit_model=:limit_model, limit_speeds_rad_s=:limit_speeds_rad_s,
        limit_torques_N_m=:limit_torques_N_m, max_torque_N_m=:max_torque_N_m, max_power_W=:max_power_W,
        limit_voltages_V=:limit_voltages_V, limit_torques_2d_N_m=:limit_torques_2d_N_m, loss_model=:loss_model,
        efficiency_percent=:efficiency_percent, efficiency_speed_rad_s=:efficiency_speed_rad_s,
        efficiency_torque_N_m=:efficiency_torque_N_m, iron_loss_W=:iron_loss_W, base_loss_W=:base_loss_W,
        loss_speeds_rad_s=:loss_speeds_rad_s, loss_torques_N_m=:loss_torques_N_m, losses_W=:losses_W,
        efficiencies_percent=:efficiencies_percent, series_resistance_Ohm=:series_resistance_Ohm,
        inertia_kg_m2=:inertia_kg_m2, damping_N_m_s_rad=:damping_N_m_s_rad, overtorque=:overtorque,
        intermittent_torques_N_m=:intermittent_torques_N_m, overtorque_time_s=:overtorque_time_s,
        recovery_time_s=:recovery_time_s, enable_switch=:enable_switch, switch_threshold=:switch_threshold,
        initial_torque_N_m=:initial_torque_N_m, initial_speed_rad_s=:initial_speed_rad_s);
    symbol_keywords=(:limit_model, :loss_model))
