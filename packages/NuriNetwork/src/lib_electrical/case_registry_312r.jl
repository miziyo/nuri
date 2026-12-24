# 작업 312r 블록의 케이스 파일 등록.

register_network_component!("dynamic_load", DynamicLoad,
    (; load_type=:load_type, minimum_voltage_V=:minimum_voltage_V, minimum_power_W=:minimum_power_W,
        reverse_conductance_S=:reverse_conductance_S, transition_width_V=:transition_width_V,
        rated_frequency_Hz=:rated_frequency_Hz, voltage_time_constant_s=:voltage_time_constant_s,
        initial_voltage_V=:initial_voltage_V, initial_angle_deg=:initial_angle_deg, initial_window=:initial_window,
        window_samples=:window_samples);
    symbol_keywords=(:load_type, :initial_window))

register_network_component!("stepper_motor_driver", StepperMotorDriver,
    (; simulation=:simulation, stepping_mode=:stepping_mode, enable_threshold_V=:enable_threshold_V,
        reverse_threshold_V=:reverse_threshold_V, output_voltage_V=:output_voltage_V,
        supply_voltage_V=:supply_voltage_V, microsteps=:microsteps, maximum_current_A=:maximum_current_A,
        step_rate_sensitivity_Hz_V=:step_rate_sensitivity_Hz_V, power_supply=:power_supply);
    symbol_keywords=(:simulation, :stepping_mode, :power_supply))

register_network_component!("unipolar_stepper_motor_driver", UnipolarStepperMotorDriver,
    (; simulation=:simulation, stepping_mode=:stepping_mode, enable_threshold_V=:enable_threshold_V,
        reverse_threshold_V=:reverse_threshold_V, output_voltage_V=:output_voltage_V,
        step_rate_sensitivity_Hz_V=:step_rate_sensitivity_Hz_V);
    symbol_keywords=(:simulation, :stepping_mode))

register_network_component!("magnetic_core", MagneticCore,
    (; path_length_m=:path_length_m, area_m2=:area_m2, saturation_magnetization_A_m=:saturation_magnetization_A_m,
        shape_A_m=:shape_A_m, interdomain_coupling=:interdomain_coupling,
        reversible_coefficient=:reversible_coefficient, bulk_coupling_A_m=:bulk_coupling_A_m, eddy=:eddy,
        lamination_thickness_m=:lamination_thickness_m, resistivity_Ohm_m=:resistivity_Ohm_m,
        geometry_coefficient=:geometry_coefficient, averaging_period_s=:averaging_period_s,
        averaging_samples=:averaging_samples, thermal=:thermal, thermal_mass_J_K=:thermal_mass_J_K,
        initial_temperature_K=:initial_temperature_K, eddy_regularization=:eddy_regularization))
