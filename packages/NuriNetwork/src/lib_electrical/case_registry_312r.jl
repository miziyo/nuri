# 작업 312r·312s 블록의 케이스 파일 등록.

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
    (; parameterization=:parameterization, path_length_m=:path_length_m, area_m2=:area_m2, remanence_T=:remanence_T,
        coercivity_A_m=:coercivity_A_m, saturation_flux_density_T=:saturation_flux_density_T,
        saturation_field_A_m=:saturation_field_A_m, bh_fields_A_m=:bh_fields_A_m, bh_densities_T=:bh_densities_T,
        saturation_magnetization_A_m=:saturation_magnetization_A_m,
        shape_A_m=:shape_A_m, interdomain_coupling=:interdomain_coupling,
        reversible_coefficient=:reversible_coefficient, bulk_coupling_A_m=:bulk_coupling_A_m, eddy=:eddy,
        lamination_thickness_m=:lamination_thickness_m, resistivity_Ohm_m=:resistivity_Ohm_m,
        geometry_coefficient=:geometry_coefficient, averaging_period_s=:averaging_period_s,
        averaging_samples=:averaging_samples, thermal=:thermal, thermal_mass_J_K=:thermal_mass_J_K,
        initial_temperature_K=:initial_temperature_K, eddy_regularization=:eddy_regularization);
    symbol_keywords=(:parameterization,))

# 작업 312s: Modular Multilevel Converter.
const EE_MMC_CASE_KEYWORDS = (; topology=:topology, fidelity=:fidelity, capacitor_voltages=:capacitor_voltages,
    submodules=:submodules, capacitance_F=:capacitance_F, capacitor_esr_Ohm=:capacitor_esr_Ohm,
    initial_capacitor_voltage_V=:initial_capacitor_voltage_V, switching_device=:switching_device,
    on_resistance_Ohm=:on_resistance_Ohm, off_conductance_S=:off_conductance_S, threshold_V=:threshold_V,
    forward_voltage_V=:forward_voltage_V, gate_trigger_voltage_V=:gate_trigger_voltage_V,
    gate_turn_off_voltage_V=:gate_turn_off_voltage_V, holding_current_A=:holding_current_A,
    diode_forward_voltage_V=:diode_forward_voltage_V, diode_on_resistance_Ohm=:diode_on_resistance_Ohm,
    diode_off_conductance_S=:diode_off_conductance_S, snubber=:snubber, snubber_resistance_Ohm=:snubber_resistance_Ohm,
    snubber_capacitance_F=:snubber_capacitance_F, zero_reference=:zero_reference)
const EE_MMC_CASE_SYMBOLS = (:topology, :fidelity, :capacitor_voltages, :switching_device, :snubber, :zero_reference)

register_network_component!("modular_multilevel_converter_arm", ModularMultilevelConverterArm, EE_MMC_CASE_KEYWORDS;
    symbol_keywords=EE_MMC_CASE_SYMBOLS)
register_network_component!("modular_multilevel_converter_leg", ModularMultilevelConverterLeg,
    (; EE_MMC_CASE_KEYWORDS..., arm_inductance_H=:arm_inductance_H, arm_resistance_Ohm=:arm_resistance_Ohm);
    symbol_keywords=EE_MMC_CASE_SYMBOLS)
register_network_component!("modular_multilevel_converter_three_phase", ModularMultilevelConverterThreePhase,
    (; EE_MMC_CASE_KEYWORDS..., arm_inductance_H=:arm_inductance_H, arm_resistance_Ohm=:arm_resistance_Ohm);
    symbol_keywords=EE_MMC_CASE_SYMBOLS)
