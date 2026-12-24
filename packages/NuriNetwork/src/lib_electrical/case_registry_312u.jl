# 작업 312u: RC Servo 케이스 파일 등록.
register_network_component!("rc_servo", RCServo,
    (; rotation_range_deg=:rotation_range_deg, pulse_width_range_s=:pulse_width_range_s, threshold_V=:threshold_V,
        initial_pulse_width_s=:initial_pulse_width_s, nominal_voltage_V=:nominal_voltage_V,
        stall_torque_N_m=:stall_torque_N_m, backdrive_torque_N_m=:backdrive_torque_N_m, time_60_deg_s=:time_60_deg_s,
        gear_ratio=:gear_ratio, rotor_inertia_kg_m2=:rotor_inertia_kg_m2, resolution_deg=:resolution_deg,
        measurement_error_deg=:measurement_error_deg, endstop_angles_deg=:endstop_angles_deg,
        endstop_stiffness_N_m_rad=:endstop_stiffness_N_m_rad, endstop_damping_N_m_s_rad=:endstop_damping_N_m_s_rad,
        signal_resistance_Ohm=:signal_resistance_Ohm, initial_angle_deg=:initial_angle_deg,
        instrumented=:instrumented))
