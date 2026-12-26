# TOML의 Simscape 매개변수 이름을 물리 부품 생성자의 키워드로 옮긴다.

const PLANETARY_MESH_KEYS = (
    ratio=:ratio, friction_model=:friction_model, efficiency=:efficiency, temperature_TLU=:temperature_table_K,
    efficiency_TLU=:efficiency_table, pwr_thr=:power_threshold_W, mu_visc=:viscous_N_m_s_rad,
    thermal_mass=:thermal_mass_J_K, temperature=:initial_temperature_K,
)
const PLANETARY_GEAR_KEYS = (
    friction_model=:friction_model, efficiency=:efficiency, temperature_TLU=:temperature_table_K,
    pwr_thr=:power_threshold_W, mu_visc=:viscous_N_m_s_rad, thermal_mass=:thermal_mass_J_K,
    T_init=:initial_temperature_K, model_inertia=:inertia,
)
const PAIRED_PLANETARY_KEYS = (;
    PLANETARY_GEAR_KEYS...,
    efficiency_sp_TLU=:sun_planet_efficiency_table, efficiency_rp_TLU=:ring_planet_efficiency_table,
    sun_inertia=:sun_inertia_kg_m2, ring_inertia=:ring_inertia_kg_m2, carrier_inertia=:carrier_inertia_kg_m2,
    carrier_radius=:carrier_radius_m, planet_inertia=:planet_inertia_kg_m2, planet_mass=:planet_mass_kg,
)

const GEAR_LOSS_KEYS = (
    friction_model=:friction_model, pwr_thr=:power_threshold_W, temperature_TLU=:temperature_table_K,
    thermal_mass=:thermal_mass_J_K, temperature=:initial_temperature_K,
)
const SYMMETRIC_GEAR_KEYS = (; GEAR_LOSS_KEYS..., efficiency=:efficiency, efficiency_TLU=:efficiency_table)
const LOAD_GEAR_KEYS = (
    T_noload=:no_load_torque_N_m, T_nom=:nominal_output_torque_N_m, efficiency_nom=:nominal_efficiency,
    w_thr=:speed_threshold_rad_s, load_TLU=:load_table_N_m, efficiency_TLU2=:efficiency_matrix,
)
const WORM_GEAR_KEYS = (;
    GEAR_LOSS_KEYS..., ratio=:ratio, thread_type=:thread_direction, friction_parameterization=:parameterization,
    pr_ang=:pressure_angle_deg, lead_ang=:lead_angle_deg, fr_coeff=:friction_coefficient,
    eff_wg=:efficiency_wg, eff_gw=:efficiency_gw, efficiency_wg_TLU=:efficiency_wg_table,
    efficiency_gw_TLU=:efficiency_gw_table, mu_visc=:directional_gear_viscous,
)

const NETWORK_COMPONENT_TYPES = (
    equation_component=(EquationComponent, (ports=:ports, parameters=:parameters, states=:states, variables=:variables,
        definitions=:definitions, flows=:flows, inputs=:inputs, outputs=:outputs, starts=:starts, equations=:equations,
        modes=:modes, transitions=:transitions, separate_fluids=:separate_fluids)),
    resistor=(Resistor, (R=:resistance_Ohm,)),
    capacitor=(Capacitor, (c=:capacitance_F, r=:series_resistance_Ohm, g=:parallel_conductance_S, vc=:initial_voltage_V)),
    inductor=(Inductor, (l=:inductance_H, r=:series_resistance_Ohm, g=:parallel_conductance_S, i_L=:initial_current_A)),
    dc_voltage_source=(DCVoltageSource, (v0=:voltage_V,)),
    ac_voltage_source=(ACVoltageSource, (amp=:amplitude_V, shift=:shift_deg, frequency=:frequency_Hz)),
    dc_current_source=(DCCurrentSource, (i0=:current_A,)),
    ac_current_source=(ACCurrentSource, (amp=:amplitude_A, shift=:shift_deg, frequency=:frequency_Hz)),
    controlled_voltage_source=(ControlledVoltageSource, (;)),
    controlled_current_source=(ControlledCurrentSource, (;)),
    voltage_sensor=(VoltageSensor, (;)),
    current_sensor=(CurrentSensor, (;)),
    floating_reference=(FloatingReference, (C=:capacitance_F, G_parasitic=:parasitic_conductance_S)),
    gyrator=(Gyrator, (G=:conductance_S,)),
    ideal_transformer=(IdealTransformer, (n=:winding_ratio,)),
    infinite_resistance=(InfiniteResistance, (;)),
    open_circuit=(OpenCircuit, (;)),
    op_amp=(OpAmp, (;)),
    rotational_electromechanical_converter=(RotationalElectromechanicalConverter, (K=:constant_V_s_rad,)),
    translational_electromechanical_converter=(TranslationalElectromechanicalConverter, (K=:constant_V_s_m,)),
    voltage_controlled_voltage_source=(VoltageControlledVoltageSource, (K=:gain,)),
    voltage_controlled_current_source=(VoltageControlledCurrentSource, (K=:transconductance_S,)),
    current_controlled_voltage_source=(CurrentControlledVoltageSource, (K=:transresistance_Ohm,)),
    current_controlled_current_source=(CurrentControlledCurrentSource, (K=:gain,)),
    switch=(ElectricalSwitch, (R_closed=:closed_resistance_Ohm, G_open=:open_conductance_S, Threshold=:threshold)),
    variable_resistor=(VariableResistor, (Rmin=:minimum_resistance_Ohm,)),
    memristor=(Memristor, (Ra=:resistance_a_Ohm, Rb=:resistance_b_Ohm, Q0=:transition_charge_C,
        x0=:initial_fraction, pwindow=:window_exponent)),
    mutual_inductor=(MutualInductor, (L1=:L1_H, L2=:L2_H, k=:coupling,
        i1=:initial_current_1_A, i2=:initial_current_2_A, perfectCoupling=:perfect_coupling)),
    thermal_resistor=(ElectricalThermalResistor, (R0=:nominal_resistance_Ohm, T0=:reference_temperature_K,
        alpha=:temperature_coefficient_1_K, thermalMassParameterization=:parameterization,
        tc=:time_constant_s, K_d=:dissipation_factor_W_K, mass=:mass_kg,
        cp=:specific_heat_J_kg_K, T=:initial_temperature_K)),
    diode=(nothing, (;)),
    mass=(Mass, (mass=:mass_kg, v=:initial_velocity_m_s)),
    inertia=(Inertia, (inertia=:inertia_kg_m2, w=:initial_velocity_rad_s)),
    translational_spring=(TranslationalSpring, (spr_rate=:stiffness_N_m, x=:initial_deformation_m)),
    rotational_spring=(RotationalSpring, (spr_rate=:stiffness_N_m_rad, phi=:initial_deformation_rad)),
    translational_damper=(TranslationalDamper, (D=:damping_N_s_m,)),
    rotational_damper=(RotationalDamper, (D=:damping_N_m_s_rad,)),
    inertia_ab=(InertiaAB, (inertia=:inertia_kg_m2, w=:initial_velocity_rad_s)),
    rotational_spring_ab=(RotationalSpringAB, (stiffness=:stiffness_N_m_rad,
        theta_rel_unloaded=:unloaded_relative_angle_rad, theta_rel=:initial_relative_angle_rad)),
    rotational_damper_ab=(RotationalDamperAB, (damping=:damping_N_m_s_rad, theta_rel=:initial_relative_angle_rad)),
    rotational_inerter_ab=(RotationalInerterAB,
        (inertance=:inertance_kg_m2, w_rel=:initial_relative_velocity_rad_s)),
    rotational_spacer_ab=(RotationalSpacerAB, (theta_rel=:relative_angle_rad,)),
    initial_relative_angle_ab=(InitialRelativeAngleAB, (theta_rel=:relative_angle_rad,)),
    torque_actuator_ab=(TorqueActuatorAB, (;)),
    external_torque_source_ab=(ExternalTorqueSourceAB, (;)),
    angular_velocity_actuator_ab=(AngularVelocityActuatorAB, (;)),
    external_angular_velocity_source_ab=(ExternalAngularVelocitySourceAB, (;)),
    rotational_motion_sensor_ab=(RotationalMotionSensorAB, (reference=:reference,
        velocity_port=:velocity, angle_port=:angle, wrap_angle=:wrap_angle, wrap_value=:wrap_lower_rad)),
    torque_sensor_ab=(TorqueSensorAB, (;)),
    rotational_interface_ab=(RotationalInterfaceAB, (angle_based_port=:angle_based_port,)),
    mass_pb=(MassPB, (mass=:mass_kg, v=:initial_velocity_m_s)),
    mass_with_length_pb=(MassWithLengthPB, (mass=:mass_kg, length=:length_m, v=:initial_velocity_m_s)),
    translational_spring_pb=(TranslationalSpringPB,
        (stiffness=:stiffness_N_m, rest_length=:rest_length_m, length=:initial_length_m)),
    translational_damper_pb=(TranslationalDamperPB, (damping=:damping_N_s_m, length=:initial_length_m)),
    translational_spacer_pb=(TranslationalSpacerPB, (length=:length_m,)),
    initial_length_pb=(InitialLengthPB, (length=:length_m,)),
    force_actuator_pb=(ForceActuatorPB, (;)),
    external_force_source_pb=(ExternalForceSourcePB, (;)),
    translational_velocity_actuator_pb=(TranslationalVelocityActuatorPB, (;)),
    external_translational_velocity_source_pb=(ExternalTranslationalVelocitySourcePB, (;)),
    translational_motion_sensor_pb=(TranslationalMotionSensorPB,
        (reference=:reference, velocity_port=:velocity, position_port=:position)),
    force_sensor_pb=(ForceSensorPB, (;)),
    translational_interface_pb=(TranslationalInterfacePB, (position_based_port=:position_based_port,)),
    relative_angle_actuator_ab=(RelativeAngleActuatorAB,
        (filter_time_constant=:filter_time_constant_s, theta_rel=:initial_angle_rad)),
    length_actuator_pb=(LengthActuatorPB,
        (filter_time_constant=:filter_time_constant_s, length=:initial_length_m)),
    wheel_and_axle_ab_pb=(WheelAndAxleABPB, (R=:radius_m, or=:orientation)),
    cam_and_follower_ab_pb=(CamAndFollowerABPB, (theta_TLU=:angles_rad, length_TLU=:lengths_m, eccentricity=:eccentricity_m)),
    isothermal_liquid_properties_il=(IsothermalLiquidPropertiesIL, (rho_L_atm=:density_kg_m3,
        bulk_modulus_model=:bulk_modulus_model, beta_gain=:bulk_modulus_gain, beta_L_atm=:bulk_modulus_Pa,
        nu_atm=:kinematic_viscosity_m2_s, air_fraction=:air_fraction, polytropic_index=:polytropic_index,
        rho_g_atm=:air_density_kg_m3, air_dissolution_model=:air_dissolution, p_crit=:critical_pressure_Pa,
        p_atm=:atmospheric_pressure_Pa, p_min=:minimum_pressure_Pa)),
    reservoir_il=(ReservoirIL, (pressure_spec=:pressure_spec, reservoir_pressure=:reservoir_pressure_Pa,
        pressure_input=:pressure_input)),
    cap_il=(CapIL, (;)),
    infinite_flow_resistance_il=(InfiniteFlowResistanceIL, (;)),
    laminar_leakage_il=(LaminarLeakageIL, (cross_section_geometry=:cross_section_geometry, diameter=:diameter_m,
        inner_diameter=:inner_diameter_m, outer_diameter=:outer_diameter_m, width=:width_m, height=:height_m,
        major_axis=:major_axis_m, minor_axis=:minor_axis_m, side_length=:side_length_m, length=:length_m,
        resistance=:resistance_Pa_s_m3)),
    flow_resistance_il=(FlowResistanceIL, (delta_p_nominal=:nominal_pressure_drop_Pa,
        mdot_nominal=:nominal_mass_flow_kg_s, laminar_fraction=:laminar_fraction)),
    local_restriction_il=(LocalRestrictionIL, (restriction_type=:restriction_type,
        restriction_area=:restriction_area_m2, min_area=:minimum_area_m2, max_area=:maximum_area_m2,
        area=:port_area_m2, Cd=:discharge_coefficient, Re_c=:critical_reynolds, pressure_recovery=:pressure_recovery)),
    constant_volume_chamber_il=(ConstantVolumeChamberIL, (volume=:volume_m3, p_I=:initial_pressure_Pa)),
    pressure_source_il=(PressureSourceIL, (source_type=:source_type, pressure_differential=:pressure_differential_Pa)),
    flow_rate_source_il=(FlowRateSourceIL, (source_type=:source_type, flow_type=:flow_type,
        mass_flow=:mass_flow_kg_s, volumetric_flow=:volumetric_flow_m3_s)),
    pressure_sensor_il=(PressureSensorIL, (pressure_measure=:pressure_measure,)),
    flow_rate_sensor_il=(FlowRateSensorIL, (sensor_type=:sensor_type,)),
    liquid_properties_sensor_il=(LiquidPropertiesSensorIL, (density_measure=:density,
        bulk_modulus_measure=:bulk_modulus, entrained_air_measure=:entrained_air,
        dynamic_viscosity_measure=:dynamic_viscosity, kinematic_viscosity_measure=:kinematic_viscosity)),
    pipe_il=(PipeIL, (length=:length_m, area=:area_m2, Dh=:hydraulic_diameter_m, length_add=:added_length_m,
        roughness=:roughness_m, Re_lam=:laminar_reynolds, Re_tur=:turbulent_reynolds, shape_factor=:shape_factor,
        dynamic_compressibility=:dynamic_compressibility, inertia=:fluid_inertia, p0=:initial_pressure_Pa,
        mdot0=:initial_mass_flow_kg_s)),
    translational_mechanical_converter_il=(TranslationalMechanicalConverterIL, (interface_area=:interface_area_m2,
        dead_volume=:dead_volume_m3, mech_orientation=:orientation, displacement_spec=:displacement_spec,
        x0=:initial_displacement_m, pressure_spec=:environment_spec, environment_pressure=:environment_pressure_Pa,
        dynamic_compressibility=:dynamic_compressibility, p0=:initial_pressure_Pa, p_nominal=:nominal_pressure_Pa)),
    rotational_mechanical_converter_il=(RotationalMechanicalConverterIL, (volume_displacement=:volume_displacement_m3_rad,
        dead_volume=:dead_volume_m3, mech_orientation=:orientation, rotation_spec=:rotation_spec,
        theta0=:initial_angle_rad, pressure_spec=:environment_spec, environment_pressure=:environment_pressure_Pa,
        dynamic_compressibility=:dynamic_compressibility, p0=:initial_pressure_Pa, p_nominal=:nominal_pressure_Pa)),
    translational_mechanical_converter_il_pb=(TranslationalMechanicalConverterILPB, (interface_area=:interface_area_m2,
        dead_volume=:dead_volume_m3, pressure_spec=:environment_spec, environment_pressure=:environment_pressure_Pa,
        dynamic_compressibility=:dynamic_compressibility, p_init=:initial_pressure_Pa, p_nominal=:nominal_pressure_Pa)),
    thermal_liquid_settings_tl=(ThermalLiquidSettingsTL, (T_TLU=:temperatures_K, p_TLU=:pressures_Pa,
        rho_TLU=:density_kg_m3, beta_TLU=:bulk_modulus_Pa, alpha_TLU=:expansion_1_K, u_TLU=:internal_energy_J_kg,
        cp_TLU=:specific_heat_J_kgK, nu_TLU=:kinematic_viscosity_m2_s, k_TLU=:conductivity_W_mK,
        T_atm=:atmospheric_temperature_K, p_atm=:atmospheric_pressure_Pa, T_min=:minimum_temperature_K,
        T_max=:maximum_temperature_K, p_min=:minimum_pressure_Pa, p_max=:maximum_pressure_Pa,
        air_fraction=:air_fraction, R_air=:air_gas_constant_J_kgK, air_dissolution_model=:air_dissolution,
        p_crit=:critical_pressure_Pa)),
    reservoir_tl=(ReservoirTL, (pressure_spec=:pressure_spec, reservoir_pressure=:reservoir_pressure_Pa,
        pressure_input=:pressure_input, reservoir_temperature=:reservoir_temperature_K,
        temperature_input=:temperature_input, area=:area_m2)),
    cap_tl=(CapTL, (;)),
    infinite_flow_resistance_tl=(InfiniteFlowResistanceTL, (;)),
    flow_resistance_tl=(FlowResistanceTL, (delta_p_nominal=:nominal_pressure_drop_Pa,
        mdot_nominal=:nominal_mass_flow_kg_s, area=:area_m2, laminar_fraction=:laminar_fraction)),
    local_restriction_tl=(LocalRestrictionTL, (restriction_type=:restriction_type,
        restriction_area=:restriction_area_m2, min_area=:minimum_area_m2, max_area=:maximum_area_m2,
        area=:area_m2, Cd=:discharge_coefficient, Re_c=:critical_reynolds, pressure_recovery=:pressure_recovery)),
    constant_volume_chamber_tl=(ConstantVolumeChamberTL, (volume=:volume_m3, num_ports=:port_count,
        area_A=:area_A_m2, area_B=:area_B_m2, area_C=:area_C_m2, area_D=:area_D_m2, p_I=:initial_pressure_Pa,
        T_I=:initial_temperature_K)),
    pressure_source_tl=(PressureSourceTL, (source_type=:source_type, pressure_differential=:pressure_differential_Pa,
        power_spec=:power_spec, area=:area_m2)),
    flow_rate_source_tl=(FlowRateSourceTL, (source_type=:source_type, flow_type=:flow_type,
        mass_flow=:mass_flow_kg_s, volumetric_flow=:volumetric_flow_m3_s, power_spec=:power_spec, area=:area_m2)),
    flow_rate_sensor_tl=(FlowRateSensorTL, (mass_flow_measure=:mass_flow, volumetric_flow_measure=:volumetric_flow,
        energy_flow_measure=:energy_flow)),
    pressure_temperature_sensor_tl=(PressureTemperatureSensorTL, (reference=:reference, pressure=:pressure,
        pressure_spec=:pressure_spec, temperature=:temperature)),
    thermodynamic_properties_sensor_tl=(ThermodynamicPropertiesSensorTL, (internal_energy=:internal_energy,
        density=:density, specific_heat=:specific_heat)),
    transport_properties_sensor_tl=(TransportPropertiesSensorTL, (dynamic_viscosity_measure=:dynamic_viscosity,
        kinematic_viscosity_measure=:kinematic_viscosity, thermal_conductivity_measure=:thermal_conductivity,
        prandtl_number_measure=:prandtl_number)),
    pipe_tl=(PipeTL, (length=:length_m, area=:area_m2, Dh=:hydraulic_diameter_m, length_add=:added_length_m,
        roughness=:roughness_m, Re_lam=:laminar_reynolds, Re_tur=:turbulent_reynolds, shape_factor=:shape_factor,
        Nu_lam=:laminar_nusselt, dynamic_compressibility=:dynamic_compressibility, inertia=:fluid_inertia,
        p0=:initial_pressure_Pa, T0=:initial_temperature_K, mdot0=:initial_mass_flow_kg_s,
        p_nominal=:nominal_pressure_Pa, T_nominal=:nominal_temperature_K)),
    external_part_tl=(ExternalPartTL, (pressure_drop=:pressure_drop_Pa, resistance=:resistance_Pa_s_kg, mass_flow=:mass_flow_kg_s,
        heat=:heat_W, heat_slope=:heat_slope_W_K, inlet_temperature=:inlet_temperature_K, volume=:volume_m3, area=:area_m2,
        p0=:initial_pressure_Pa, T0=:initial_temperature_K)),
    translational_mechanical_converter_tl=(TranslationalMechanicalConverterTL, (interface_area=:interface_area_m2,
        dead_volume=:dead_volume_m3, mech_orientation=:orientation, displacement_spec=:displacement_spec,
        x0=:initial_displacement_m, environment_spec=:environment_spec, environment_pressure=:environment_pressure_Pa,
        dynamic_compressibility=:dynamic_compressibility, p0=:initial_pressure_Pa, T0=:initial_temperature_K,
        p_nominal=:nominal_pressure_Pa, T_nominal=:nominal_temperature_K)),
    rotational_mechanical_converter_tl=(RotationalMechanicalConverterTL, (volume_displacement=:volume_displacement_m3_rad,
        dead_volume=:dead_volume_m3, area=:area_m2, mech_orientation=:orientation, rotation_spec=:rotation_spec,
        theta0=:initial_angle_rad, environment_spec=:environment_spec, environment_pressure=:environment_pressure_Pa,
        dynamic_compressibility=:dynamic_compressibility, p0=:initial_pressure_Pa, T0=:initial_temperature_K,
        p_nominal=:nominal_pressure_Pa, T_nominal=:nominal_temperature_K)),
    gas_properties_g=(GasPropertiesG, (R=:gas_constant_J_kgK, Z=:compressibility_factor, T_ref=:reference_temperature_K,
        h_ref=:reference_enthalpy_J_kg, cp_ref=:specific_heat_J_kgK, mu_ref=:dynamic_viscosity_Pa_s,
        k_ref=:thermal_conductivity_W_mK, T_min=:minimum_temperature_K, T_max=:maximum_temperature_K,
        p_min=:minimum_pressure_Pa, p_max=:maximum_pressure_Pa, T_atm=:atmospheric_temperature_K,
        p_atm=:atmospheric_pressure_Pa, Mach_rev=:reversal_mach, gas_spec=:gas_model, T_TLU=:temperatures_K,
        p_TLU=:pressures_Pa, h_TLU=:enthalpies_J_kg, cp_TLU=:specific_heats_J_kgK, mu_TLU=:viscosities_Pa_s,
        k_TLU=:conductivities_W_mK, rho_TLU=:densities_kg_m3, s_TLU=:entropies_J_kgK, beta_TLU=:bulk_moduli_Pa,
        alpha_TLU=:expansion_coefficients_1_K)),
    reservoir_g=(ReservoirG, (pressure_spec=:pressure_spec, reservoir_pressure=:reservoir_pressure_Pa,
        pressure_input=:pressure_input, reservoir_temperature=:reservoir_temperature_K,
        temperature_input=:temperature_input, area_A=:area_m2)),
    cap_g=(CapG, (;)),
    infinite_flow_resistance_g=(InfiniteFlowResistanceG, (;)),
    flow_resistance_g=(FlowResistanceG, (delta_p_nominal=:nominal_pressure_drop_Pa,
        mdot_nominal=:nominal_mass_flow_kg_s, rho_nominal=:nominal_density_kg_m3, area=:area_m2,
        laminar_fraction=:laminar_fraction)),
    local_restriction_g=(LocalRestrictionG, (restriction_type=:restriction_type,
        restriction_area=:restriction_area_m2, min_area=:minimum_area_m2, max_area=:maximum_area_m2,
        area=:area_m2, Cd=:discharge_coefficient, B_lam=:laminar_pressure_ratio)),
    constant_volume_chamber_g=(ConstantVolumeChamberG, (volume=:volume_m3, num_ports=:port_count,
        area_A=:area_A_m2, area_B=:area_B_m2, area_C=:area_C_m2, area_D=:area_D_m2, p_I=:initial_pressure_Pa,
        T_I=:initial_temperature_K)),
    pressure_source_g=(PressureSourceG, (source_type=:source_type, pressure_differential=:pressure_differential_Pa,
        power_spec=:power_spec, area_A=:area_A_m2, area_B=:area_B_m2)),
    flow_rate_source_g=(FlowRateSourceG, (source_type=:source_type, flow_type=:flow_type,
        mass_flow=:mass_flow_kg_s, volumetric_flow=:volumetric_flow_m3_s,
        volumetric_flow_conditions=:volumetric_flow_conditions, p_std=:standard_pressure_Pa,
        T_std=:standard_temperature_K, power_spec=:power_spec, area_A=:area_A_m2, area_B=:area_B_m2)),
    flow_rate_sensor_g=(FlowRateSensorG, (mass_flow_measure=:mass_flow, volumetric_flow_measure=:volumetric_flow,
        energy_flow_measure=:energy_flow, volumetric_flow_conditions=:volumetric_flow_conditions,
        p_std=:standard_pressure_Pa, T_std=:standard_temperature_K)),
    mach_number_sensor_g=(MachNumberSensorG, (area=:area_m2,)),
    pressure_temperature_sensor_g=(PressureTemperatureSensorG, (reference=:reference, pressure=:pressure,
        pressure_spec=:pressure_spec, temperature=:temperature)),
    thermodynamic_properties_sensor_g=(ThermodynamicPropertiesSensorG, (enthalpy=:enthalpy, density=:density,
        specific_heat=:specific_heat, entropy=:entropy, s_std=:reference_entropy_J_kgK, p_std=:reference_pressure_Pa,
        T_std=:reference_temperature_K)),
    transport_properties_sensor_g=(TransportPropertiesSensorG, (dynamic_viscosity_measure=:dynamic_viscosity,
        kinematic_viscosity_measure=:kinematic_viscosity, thermal_conductivity_measure=:thermal_conductivity,
        prandtl_number_measure=:prandtl_number)),
    pipe_g=(PipeG, (length=:length_m, area=:area_m2, Dh=:hydraulic_diameter_m, length_add=:added_length_m,
        roughness=:roughness_m, Re_lam=:laminar_reynolds, Re_tur=:turbulent_reynolds, shape_factor=:shape_factor,
        Nu_lam=:laminar_nusselt, dynamic_compressibility=:dynamic_compressibility, inertia=:fluid_inertia,
        p_init=:initial_pressure_Pa, T_init=:initial_temperature_K, mdot_init=:initial_mass_flow_kg_s)),
    translational_mechanical_converter_g=(TranslationalMechanicalConverterG, (interface_area=:interface_area_m2,
        dead_volume=:dead_volume_m3, area_A=:area_A_m2, mech_orientation=:orientation,
        displacement_spec=:displacement_spec, length_init=:initial_displacement_m, environment_spec=:environment_spec,
        environment_pressure=:environment_pressure_Pa, p_I=:initial_pressure_Pa, T_I=:initial_temperature_K)),
    rotational_mechanical_converter_g=(RotationalMechanicalConverterG,
        (volume_displacement=:volume_displacement_m3_rad, dead_volume=:dead_volume_m3, area_A=:area_A_m2,
        mech_orientation=:orientation, rotation_spec=:rotation_spec, theta_init=:initial_angle_rad,
        environment_spec=:environment_spec, environment_pressure=:environment_pressure_Pa, p_I=:initial_pressure_Pa,
        T_I=:initial_temperature_K)),
    moist_air_properties_ma=(MoistAirPropertiesMA, (T_TLU=:temperatures_K, p_ws_TLU=:saturation_pressure_Pa,
        h_w_vap_TLU=:phase_change_enthalpy_J_kg, h_a_TLU=:air_enthalpy_J_kg, h_w_TLU=:vapor_enthalpy_J_kg,
        mu_a_TLU=:air_viscosity_Pa_s, mu_w_TLU=:vapor_viscosity_Pa_s, k_a_TLU=:air_conductivity_W_mK,
        k_w_TLU=:vapor_conductivity_W_mK, R_a=:dry_air_gas_constant_J_kgK, R_w=:vapor_gas_constant_J_kgK,
        D_w=:vapor_diffusivity_m2_s, p_min=:minimum_pressure_Pa, p_max=:maximum_pressure_Pa,
        T_min=:minimum_temperature_K, T_max=:maximum_temperature_K, p_atm=:atmospheric_pressure_Pa,
        T_atm=:atmospheric_temperature_K)),
    reservoir_ma=(ReservoirMA, (pressure_spec=:pressure_spec, reservoir_pressure=:reservoir_pressure_Pa,
        pressure_input=:pressure_input, temperature_spec=:temperature_spec,
        reservoir_temperature=:reservoir_temperature_K, temperature_input=:temperature_input,
        humidity_spec=:humidity_spec, humidity=:humidity_value, humidity_input=:humidity_input,
        RH_ws=:saturation_humidity, area_A=:area_m2)),
    cap_ma=(CapMA, (;)),
    infinite_flow_resistance_ma=(InfiniteFlowResistanceMA, (;)),
    flow_resistance_ma=(FlowResistanceMA, (delta_p_nominal=:nominal_pressure_drop_Pa,
        mdot_nominal=:nominal_mass_flow_kg_s, rho_nominal=:nominal_density_kg_m3, area=:area_m2,
        laminar_fraction=:laminar_fraction)),
    local_restriction_ma=(LocalRestrictionMA, (restriction_type=:restriction_type,
        restriction_area=:restriction_area_m2, min_area=:minimum_area_m2, max_area=:maximum_area_m2,
        area=:area_m2, Cd=:discharge_coefficient, B_lam=:laminar_pressure_ratio)),
    constant_volume_chamber_ma=(ConstantVolumeChamberMA, (volume=:volume_m3, num_ports=:port_count,
        area_A=:area_A_m2, area_B=:area_B_m2, area_C=:area_C_m2, area_D=:area_D_m2, RH_ws=:saturation_humidity,
        time_constant_cond=:condensation_time_constant_s, p_init=:initial_pressure_Pa,
        T_init=:initial_temperature_K, humidity_spec=:humidity_spec, humidity_init=:initial_humidity,
        moisture_trace_gas_source=:moisture_trace_gas_source, moisture_source_spec=:moisture_source_spec,
        vapor_from_liquid=:vapor_from_liquid, moisture_mass_flow=:moisture_mass_flow_kg_s,
        moisture_temperature_spec=:moisture_temperature_spec, moisture_temperature=:moisture_temperature_K,
        trace_gas_mass_flow=:trace_gas_mass_flow_kg_s, trace_gas_temperature_spec=:trace_gas_temperature_spec,
        trace_gas_temperature=:trace_gas_temperature_K)),
    pipe_ma=(PipeMA, (length=:length_m, area=:area_m2, Dh=:hydraulic_diameter_m, length_add=:added_length_m,
        roughness=:roughness_m, Re_lam=:laminar_reynolds, Re_tur=:turbulent_reynolds, shape_factor=:shape_factor,
        Nu_lam=:laminar_nusselt, wall_condensation=:wall_condensation, RH_ws=:saturation_humidity,
        time_constant_cond=:condensation_time_constant_s, p_init=:initial_pressure_Pa,
        T_init=:initial_temperature_K, humidity_spec=:humidity_spec, humidity_init=:initial_humidity,
        moisture_trace_gas_source=:moisture_trace_gas_source, moisture_source_spec=:moisture_source_spec,
        vapor_from_liquid=:vapor_from_liquid, moisture_mass_flow=:moisture_mass_flow_kg_s,
        moisture_temperature_spec=:moisture_temperature_spec, moisture_temperature=:moisture_temperature_K,
        trace_gas_mass_flow=:trace_gas_mass_flow_kg_s, trace_gas_temperature_spec=:trace_gas_temperature_spec,
        trace_gas_temperature=:trace_gas_temperature_K)),
    translational_mechanical_converter_ma=(TranslationalMechanicalConverterMA, (interface_area=:interface_area_m2,
        dead_volume=:dead_volume_m3, area_A=:area_A_m2, mech_orientation=:orientation,
        displacement_spec=:displacement_spec, length_init=:initial_displacement_m, environment_spec=:environment_spec,
        environment_pressure=:environment_pressure_Pa, RH_ws=:saturation_humidity,
        time_constant_cond=:condensation_time_constant_s, p_init=:initial_pressure_Pa,
        T_init=:initial_temperature_K, humidity_spec=:humidity_spec, humidity_init=:initial_humidity,
        moisture_trace_gas_source=:moisture_trace_gas_source, moisture_source_spec=:moisture_source_spec,
        vapor_from_liquid=:vapor_from_liquid, moisture_mass_flow=:moisture_mass_flow_kg_s,
        moisture_temperature_spec=:moisture_temperature_spec, moisture_temperature=:moisture_temperature_K,
        trace_gas_mass_flow=:trace_gas_mass_flow_kg_s, trace_gas_temperature_spec=:trace_gas_temperature_spec,
        trace_gas_temperature=:trace_gas_temperature_K)),
    rotational_mechanical_converter_ma=(RotationalMechanicalConverterMA,
        (volume_displacement=:volume_displacement_m3_rad, dead_volume=:dead_volume_m3, area_A=:area_A_m2,
        mech_orientation=:orientation, rotation_spec=:rotation_spec, theta_init=:initial_angle_rad,
        environment_spec=:environment_spec, environment_pressure=:environment_pressure_Pa,
        RH_ws=:saturation_humidity, time_constant_cond=:condensation_time_constant_s, p_init=:initial_pressure_Pa,
        T_init=:initial_temperature_K, humidity_spec=:humidity_spec, humidity_init=:initial_humidity,
        moisture_trace_gas_source=:moisture_trace_gas_source, moisture_source_spec=:moisture_source_spec,
        vapor_from_liquid=:vapor_from_liquid, moisture_mass_flow=:moisture_mass_flow_kg_s,
        moisture_temperature_spec=:moisture_temperature_spec, moisture_temperature=:moisture_temperature_K,
        trace_gas_mass_flow=:trace_gas_mass_flow_kg_s, trace_gas_temperature_spec=:trace_gas_temperature_spec,
        trace_gas_temperature=:trace_gas_temperature_K)),
    moisture_source_ma=(MoistureSourceMA, (source_type=:source_type, moisture_source_spec=:moisture_source_spec,
        vapor_from_liquid=:vapor_from_liquid, moisture_mass_flow=:moisture_mass_flow_kg_s,
        temperature_spec=:temperature_spec, moisture_temperature=:moisture_temperature_K)),
    trace_gas_source_ma=(TraceGasSourceMA, (source_type=:source_type, trace_gas_mass_flow=:trace_gas_mass_flow_kg_s,
        temperature_spec=:temperature_spec, trace_gas_temperature=:trace_gas_temperature_K)),
    pressure_temperature_sensor_ma=(PressureTemperatureSensorMA, (reference=:reference, pressure=:pressure,
        pressure_spec=:pressure_spec, temperature=:temperature)),
    flow_rate_sensor_ma=(FlowRateSensorMA, (mass_flow_measure=:mass_flow, volumetric_flow_measure=:volumetric_flow,
        energy_flow_measure=:energy_flow, vapor_flow_measure=:vapor_flow,
        volumetric_flow_conditions=:volumetric_flow_conditions, p_std=:standard_pressure_Pa,
        T_std=:standard_temperature_K, RH_std=:standard_relative_humidity)),
    moisture_trace_gas_sensor_ma=(MoistureTraceGasSensorMA, (humidity_on=:humidity, humidity_spec=:humidity_spec,
        RH_ws=:saturation_humidity, trace_gas_on=:trace_gas, trace_gas_spec=:trace_gas_spec,
        water_droplets_on=:water_droplets)),
    thermodynamic_properties_sensor_ma=(ThermodynamicPropertiesSensorMA, (enthalpy=:enthalpy, density=:density,
        specific_heat=:specific_heat, entropy=:entropy, enthalpy_reference=:enthalpy_reference,
        measurement_mass_spec=:measurement_basis)),
    transport_properties_sensor_ma=(TransportPropertiesSensorMA, (dynamic_viscosity_measure=:dynamic_viscosity,
        kinematic_viscosity_measure=:kinematic_viscosity, thermal_conductivity_measure=:thermal_conductivity,
        prandtl_number_measure=:prandtl_number)),
    pressure_source_ma=(PressureSourceMA, (source_type=:source_type, pressure_differential=:pressure_differential_Pa,
        power_spec=:power_spec, area_A=:area_A_m2, area_B=:area_B_m2)),
    flow_rate_source_ma=(FlowRateSourceMA, (source_type=:source_type, flow_type=:flow_type,
        mass_flow=:mass_flow_kg_s, volumetric_flow=:volumetric_flow_m3_s,
        volumetric_flow_conditions=:volumetric_flow_conditions, p_std=:standard_pressure_Pa,
        T_std=:standard_temperature_K, RH_std=:standard_relative_humidity, power_spec=:power_spec,
        area_A=:area_A_m2, area_B=:area_B_m2)),
    moisture_separator_ma=(MoistureSeparatorMA, (fraction_vapor_removed=:fraction_vapor_removed,
        vapor_condensed=:vapor_condensed, fraction_droplets_removed=:fraction_droplets_removed,
        delta_p_nominal=:nominal_pressure_drop_Pa, mdot_nominal=:nominal_mass_flow_kg_s,
        rho_nominal=:nominal_density_kg_m3, area=:area_m2, laminar_fraction=:laminar_fraction)),
    two_phase_fluid_properties_2p=(TwoPhaseFluidProperties2P, (u_min=:minimum_internal_energy_J_kg,
        u_max=:maximum_internal_energy_J_kg, p_TLU=:pressures_Pa, p_crit=:critical_pressure_Pa,
        p_atm=:atmospheric_pressure_Pa, q_rev=:reversal_pressure_Pa, unorm_liq=:unorm_liquid, v_liq=:specific_volume_liquid_m3_kg,
        s_liq=:entropy_liquid_J_kgK, T_liq=:temperature_liquid_K, nu_liq=:kinematic_viscosity_liquid_m2_s,
        k_liq=:conductivity_liquid_W_mK, Pr_liq=:prandtl_liquid, u_sat_liq=:saturated_liquid_energy_J_kg,
        unorm_vap=:unorm_vapor, v_vap=:specific_volume_vapor_m3_kg, s_vap=:entropy_vapor_J_kgK,
        T_vap=:temperature_vapor_K, nu_vap=:kinematic_viscosity_vapor_m2_s, k_vap=:conductivity_vapor_W_mK,
        Pr_vap=:prandtl_vapor, u_sat_vap=:saturated_vapor_energy_J_kg)),
    reservoir_2p=(Reservoir2P, (pressure_spec=:pressure_spec, reservoir_pressure=:reservoir_pressure_Pa,
        energy_spec=:energy_spec, reservoir_temperature=:reservoir_temperature_K, reservoir_quality=:reservoir_quality,
        reservoir_void_fraction=:reservoir_void_fraction, reservoir_enthalpy=:reservoir_enthalpy_J_kg,
        reservoir_internal_energy=:reservoir_internal_energy_J_kg, reservoir_subcooling=:reservoir_subcooling_K,
        reservoir_superheating=:reservoir_superheating_K, area_A=:area_m2)),
    cap_2p=(Cap2P, (;)),
    infinite_flow_resistance_2p=(InfiniteFlowResistance2P, (;)),
    flow_resistance_2p=(FlowResistance2P, (delta_p_nominal=:nominal_pressure_drop_Pa,
        mdot_nominal=:nominal_mass_flow_kg_s, v_nominal=:nominal_specific_volume_m3_kg, area=:area_m2,
        laminar_fraction=:laminar_fraction)),
    local_restriction_2p=(LocalRestriction2P, (restriction_type=:restriction_type,
        restriction_area=:restriction_area_m2, min_area=:minimum_area_m2, max_area=:maximum_area_m2,
        area=:area_m2, Cd=:discharge_coefficient, B_lam=:laminar_pressure_ratio,
        pressure_loss_model=:pressure_loss_model)),
    constant_volume_chamber_2p=(ConstantVolumeChamber2P, (volume=:volume_m3, num_ports=:port_count,
        area_A=:area_A_m2, area_B=:area_B_m2, area_C=:area_C_m2, area_D=:area_D_m2, energy_spec=:energy_spec,
        p_init=:initial_pressure_Pa, T_init=:initial_temperature_K, x_init=:initial_quality,
        alpha_init=:initial_void_fraction, h_init=:initial_enthalpy_J_kg, u_init=:initial_internal_energy_J_kg,
        time_constant=:time_constant_s)),
    flow_rate_sensor_2p=(FlowRateSensor2P, (mass_flow_measure=:mass_flow, volumetric_flow_measure=:volumetric_flow,
        energy_flow_measure=:energy_flow)),
    pressure_internal_energy_sensor_2p=(PressureInternalEnergySensor2P, (reference=:reference, pressure=:pressure,
        pressure_spec=:pressure_spec, temperature=:temperature, internal_energy=:internal_energy)),
    saturation_properties_sensor_2p=(SaturationPropertiesSensor2P, (temperature_measure=:temperature_measure,
        pressure_measure=:pressure_measure, energy_measure=:energy_measure, density_measure=:density_measure)),
    thermodynamic_properties_sensor_2p=(ThermodynamicPropertiesSensor2P, (temperature=:temperature,
        enthalpy=:enthalpy, density=:density, specific_volume=:specific_volume, entropy=:entropy)),
    transport_properties_sensor_2p=(TransportPropertiesSensor2P, (dynamic_viscosity_measure=:dynamic_viscosity_measure,
        kinematic_viscosity_measure=:kinematic_viscosity_measure,
        thermal_conductivity_measure=:thermal_conductivity_measure, prandtl_number_measure=:prandtl_number_measure)),
    vapor_quality_sensor_2p=(VaporQualitySensor2P, (vapor_fraction_spec=:vapor_fraction_spec,)),
    pressure_source_2p=(PressureSource2P, (source_type=:source_type, pressure_differential=:pressure_differential_Pa,
        power_spec=:power_spec, area_A=:area_A_m2, area_B=:area_B_m2)),
    flow_rate_source_2p=(FlowRateSource2P, (source_type=:source_type, flow_type=:flow_type,
        mass_flow=:mass_flow_kg_s, volumetric_flow=:volumetric_flow_m3_s, power_spec=:power_spec, area_A=:area_A_m2,
        area_B=:area_B_m2)),
    pipe_2p=(Pipe2P, (length=:length_m, area=:area_m2, Dh=:hydraulic_diameter_m, length_add=:added_length_m,
        roughness=:roughness_m, Re_lam=:laminar_reynolds, Re_tur=:turbulent_reynolds, shape_factor=:shape_factor,
        Nu_lam=:laminar_nusselt, inertia=:fluid_inertia, energy_spec=:energy_spec, p_init=:initial_pressure_Pa,
        T_init=:initial_temperature_K, x_init=:initial_quality, alpha_init=:initial_void_fraction,
        h_init=:initial_enthalpy_J_kg, u_init=:initial_internal_energy_J_kg, mdot0=:initial_mass_flow_kg_s,
        time_constant=:time_constant_s)),
    translational_mechanical_converter_2p=(TranslationalMechanicalConverter2P, (interface_area=:interface_area_m2,
        dead_volume=:dead_volume_m3, area_A=:area_A_m2, mech_orientation=:orientation,
        displacement_spec=:displacement_spec, length_init=:initial_displacement_m, environment_spec=:environment_spec,
        environment_pressure=:environment_pressure_Pa, energy_spec=:energy_spec, p_init=:initial_pressure_Pa,
        T_init=:initial_temperature_K, x_init=:initial_quality, alpha_init=:initial_void_fraction,
        h_init=:initial_enthalpy_J_kg, u_init=:initial_internal_energy_J_kg, time_constant=:time_constant_s)),
    rotational_mechanical_converter_2p=(RotationalMechanicalConverter2P,
        (volume_displacement=:volume_displacement_m3_rad, dead_volume=:dead_volume_m3, area_A=:area_A_m2,
        mech_orientation=:orientation, rotation_spec=:rotation_spec, theta_init=:initial_angle_rad,
        environment_spec=:environment_spec, environment_pressure=:environment_pressure_Pa, energy_spec=:energy_spec,
        p_init=:initial_pressure_Pa, T_init=:initial_temperature_K, x_init=:initial_quality,
        alpha_init=:initial_void_fraction, h_init=:initial_enthalpy_J_kg, u_init=:initial_internal_energy_J_kg,
        time_constant=:time_constant_s)),
    custom_hydraulic_fluid=(CustomHydraulicFluid, (density=:density_kg_m3, viscosity_kin=:kinematic_viscosity_m2_s,
        bulk=:bulk_modulus_Pa, alpha=:air_fraction)),
    constant_area_hydraulic_orifice=(ConstantAreaHydraulicOrifice, (area=:area_m2, C_d=:discharge_coefficient,
        lam_spec=:laminar_spec, B_lam=:laminar_pressure_ratio, Re_cr=:critical_reynolds)),
    variable_area_hydraulic_orifice=(VariableAreaHydraulicOrifice, (C_d=:discharge_coefficient,
        min_area=:minimum_area_m2, lam_spec=:laminar_spec, B_lam=:laminar_pressure_ratio, Re_cr=:critical_reynolds)),
    linear_hydraulic_resistance=(LinearHydraulicResistance, (resistance=:resistance_Pa_s_m3,)),
    fluid_inertia=(FluidInertia, (area=:area_m2, length=:length_m, q=:initial_flow_rate_m3_s)),
    hydraulic_cap=(HydraulicCap, (;)),
    infinite_hydraulic_resistance=(InfiniteHydraulicResistance, (;)),
    hydraulic_resistive_tube=(HydraulicResistiveTube, (cs_type=:cross_section, d_in=:diameter_m, area=:area_m2,
        D_h=:hydraulic_diameter_m, s_factor=:shape_factor, length=:length_m, length_ad=:added_length_m,
        roughness=:roughness_m, Re_lam=:laminar_reynolds, Re_turb=:turbulent_reynolds)),
    constant_volume_hydraulic_chamber=(ConstantVolumeHydraulicChamber, (ch_sp=:chamber_specification,
        ch_volume=:volume_m3, d_in=:diameter_m, length=:length_m, wall_type=:wall_type,
        pr_r_coef=:pressure_diameter_coefficient_m_Pa, time_const=:time_constant_s, k_sh=:specific_heat_ratio,
        pressure=:initial_pressure_Pa, diameter_incr=:initial_diameter_increase_m)),
    variable_hydraulic_chamber=(VariableHydraulicChamber, (V_dead=:dead_volume_m3, k_sh=:specific_heat_ratio,
        pressure=:initial_pressure_Pa)),
    hydraulic_piston_chamber=(HydraulicPistonChamber, (area=:piston_area_m2, init_pos=:initial_position_m,
        or=:orientation, V_dead=:dead_volume_m3, k_sh=:specific_heat_ratio, pressure=:initial_pressure_Pa)),
    hydraulic_pressure_source=(HydraulicPressureSource, (source_type=:source_type, commanded_pressure=:pressure_Pa)),
    hydraulic_flow_rate_source=(HydraulicFlowRateSource, (source_type=:source_type,
        commanded_flow_rate=:flow_rate_m3_s)),
    hydraulic_mass_flow_rate_source=(HydraulicMassFlowRateSource, (source_type=:source_type,
        commanded_mass_flow=:mass_flow_kg_s)),
    hydraulic_pressure_sensor=(HydraulicPressureSensor, (;)),
    hydraulic_flow_rate_sensor=(HydraulicFlowRateSensor, (;)),
    interface_h_il=(InterfaceHIL, (;)),
    translational_hydro_mechanical_converter=(TranslationalHydroMechanicalConverter, (area=:piston_area_m2,
        or=:orientation, compressibility=:compressibility, displacement_spec=:displacement_spec,
        init_pos=:initial_position_m, V_dead=:dead_volume_m3, k_sh=:specific_heat_ratio,
        initial_pressure=:initial_pressure_Pa)),
    rotational_hydro_mechanical_converter=(RotationalHydroMechanicalConverter, (D=:displacement_m3_rad,
        or=:orientation, compressibility=:compressibility, rotation_spec=:rotation_spec,
        initial_angle=:initial_angle_rad, V_dead=:dead_volume_m3, k_sh=:specific_heat_ratio,
        initial_pressure=:initial_pressure_Pa)),
    mechanical_translational_properties_pb=(MechanicalTranslationalPropertiesPB,
        (gravity=:gravity_m_s2, beta=:incline_rad)),
    translational_friction=(TranslationalFriction, (
        brkwy_frc=:breakaway_force_N, brkwy_vel=:breakaway_velocity_m_s, Col_frc=:coulomb_force_N,
        visc_coef=:viscous_coefficient_N_s_m)),
    rotational_friction=(RotationalFriction, (
        brkwy_trq=:breakaway_torque_N_m, brkwy_vel=:breakaway_velocity_rad_s, Col_trq=:coulomb_torque_N_m,
        visc_coef=:viscous_coefficient_N_m_s_rad)),
    rotational_friction_ab=(RotationalFrictionAB, (
        normal_force=:normal_force_N, radius=:radius_m, breakaway_coefficient=:breakaway_coefficient,
        breakaway_velocity=:breakaway_velocity_rad_s, coulomb_coefficient=:coulomb_coefficient,
        viscous_coefficient=:viscous_coefficient_N_m_s_rad, normal_force_spec=:normal_force_spec)),
    inertia_with_friction_ab=(InertiaWithFrictionAB, (
        inertia=:inertia_kg_m2, w=:initial_velocity_rad_s, normal_force=:normal_force_N, radius=:radius_m,
        breakaway_coefficient=:breakaway_coefficient, breakaway_velocity=:breakaway_velocity_rad_s,
        coulomb_coefficient=:coulomb_coefficient, viscous_coefficient=:viscous_coefficient_N_m_s_rad)),
    translational_friction_pb=(TranslationalFrictionPB, (
        normal_force=:normal_force_N, breakaway_coefficient=:breakaway_coefficient,
        breakaway_velocity=:breakaway_velocity_m_s, coulomb_coefficient=:coulomb_coefficient,
        viscous_coefficient=:viscous_coefficient_N_s_m, normal_force_spec=:normal_force_spec)),
    mass_with_friction_pb=(MassWithFrictionPB, (
        mass=:mass_kg, v=:initial_velocity_m_s, normal_force=:external_normal_force_N,
        breakaway_coefficient=:breakaway_coefficient, breakaway_velocity=:breakaway_velocity_m_s,
        coulomb_coefficient=:coulomb_coefficient, viscous_coefficient=:viscous_coefficient_N_s_m)),
    mass_with_length_friction_pb=(MassWithLengthFrictionPB, (
        mass=:mass_kg, length=:length_m, v=:initial_velocity_m_s, normal_force=:external_normal_force_N,
        breakaway_coefficient=:breakaway_coefficient, breakaway_velocity=:breakaway_velocity_m_s,
        coulomb_coefficient=:coulomb_coefficient, viscous_coefficient=:viscous_coefficient_N_s_m)),
    rotational_hard_stop_ab=(RotationalHardStopAB, (
        model=:model, stiffness=:stiffness_N_m_rad, damping=:damping_N_m_s_rad, transition=:transition_rad,
        theta_rel=:initial_angle_rad, restitution=:restitution, velocity_tolerance=:velocity_tolerance_rad_s,
        torque_tolerance=:torque_tolerance_N_m)),
    translational_hard_stop_pb=(TranslationalHardStopPB, (
        model=:model, stiffness=:stiffness_N_m, damping=:damping_N_s_m, transition=:transition_m,
        length=:initial_length_m, restitution=:restitution, velocity_tolerance=:velocity_tolerance_m_s,
        force_tolerance=:force_tolerance_N)),
    translational_hard_stop=(TranslationalHardStop, (
        upper_bnd=:upper_bound_m, lower_bnd=:lower_bound_m, model=:model,
        stiff_up=:upper_stiffness_N_m, stiff_low=:lower_stiffness_N_m,
        D_up=:upper_damping_N_s_m, D_low=:lower_damping_N_s_m, transition=:transition_m, x=:initial_position_m,
        coeff_rest=:restitution, v_tol=:velocity_tolerance_m_s, f_tol=:force_tolerance_N)),
    rotational_hard_stop=(RotationalHardStop, (
        upper_bnd=:upper_bound_rad, lower_bnd=:lower_bound_rad, model=:model,
        stiff_up=:upper_stiffness_N_m_rad, stiff_low=:lower_stiffness_N_m_rad,
        D_up=:upper_damping_N_m_s_rad, D_low=:lower_damping_N_m_s_rad, transition=:transition_rad,
        phi=:initial_angle_rad, coeff_rest=:restitution, w_tol=:velocity_tolerance_rad_s, trq_tol=:torque_tolerance_N_m)),
    translational_inerter=(TranslationalInerter, (B=:inertance_kg, v=:initial_velocity_m_s)),
    rotational_inerter=(RotationalInerter, (B=:inertance_kg_m2, w=:initial_velocity_rad_s)),
    controlled_force_source=(ControlledForceSource, (;)),
    controlled_torque_source=(ControlledTorqueSource, (;)),
    controlled_velocity_source=(ControlledVelocitySource, (;)),
    controlled_angular_velocity_source=(ControlledAngularVelocitySource, (;)),
    translational_motion_sensor=(TranslationalMotionSensor, (offset=:initial_position_m,)),
    rotational_motion_sensor=(RotationalMotionSensor, (offset=:initial_angle_rad,)),
    rotational_multibody_interface=(RotationalMultibodyInterface, (
        velocity_filter=:velocity_filter_s, initial_velocity=:initial_velocity_rad_s)),
    translational_multibody_interface=(TranslationalMultibodyInterface, (
        velocity_filter=:velocity_filter_s, initial_velocity=:initial_velocity_m_s)),
    force_sensor=(ForceSensor, (;)),
    torque_sensor=(TorqueSensor, (;)),
    gear_box=(GearBox, (ratio=:ratio,)),
    lever=(Lever, (arm_AC=:arm_AC_m, arm_BC=:arm_BC_m)),
    wheel_and_axle=(WheelAndAxle, (R=:radius_m, or=:orientation)),
    simple_gear=(SimpleGear, (;
        ratio=:ratio, rotation_direction=:output_direction, mu_visc=:mu_visc, SYMMETRIC_GEAR_KEYS..., LOAD_GEAR_KEYS...,
        enable_backlash=:enable_backlash, hardstop_model=:hard_stop_model, backlash_distance=:backlash_m,
        r_base=:base_radius_m, transition=:transition_m, backlash_stiffness=:stiffness_N_m,
        backlash_damping=:damping_N_s_m, coeff_rest=:restitution, v_tol=:velocity_tolerance_m_s,
        f_tol=:force_tolerance_N, tau=:thermal_time_constant_s, x_backlash=:initial_position_m)),
    simple_gear_variable_efficiency=(SimpleGearVariableEfficiency, (
        ratio=:ratio, rotation_direction=:output_direction, min_efficiency=:minimum_efficiency,
        pwr_thr=:power_threshold_W, mu_visc=:mu_visc, thermal_port=:thermal_port,
        thermal_mass=:thermal_mass_J_K, temperature=:initial_temperature_K)),
    sun_planet=(SunPlanet, PLANETARY_MESH_KEYS),
    ring_planet=(RingPlanet, PLANETARY_MESH_KEYS),
    planet_planet=(PlanetPlanet, PLANETARY_MESH_KEYS),
    planetary_gear=(PlanetaryGear, (; rs_ratio=:ring_sun_ratio, PAIRED_PLANETARY_KEYS...)),
    compound_planetary_gear=(CompoundPlanetaryGear, (;
        rp_ratio=:ring_planet_ratio, ps_ratio=:planet_sun_ratio, PAIRED_PLANETARY_KEYS...)),
    double_pinion_planetary_gear=(DoublePinionPlanetaryGear, (;
        rs_ratio=:ring_sun_ratio, popi_ratio=:outer_inner_planet_ratio, PLANETARY_GEAR_KEYS...,
        efficiency_sp_TLU=:sun_planet_efficiency_table, efficiency_rp_TLU=:ring_planet_efficiency_table,
        efficiency_pp_TLU=:planet_planet_efficiency_table,
        sun_inertia=:sun_inertia_kg_m2, sun_radius=:sun_radius_m, ring_inertia=:ring_inertia_kg_m2,
        carrier_inertia=:carrier_inertia_kg_m2, inner_planet_inertia=:inner_planet_inertia_kg_m2,
        inner_planet_mass=:inner_planet_mass_kg, inner_planet_radius=:inner_planet_radius_m,
        outer_planet_inertia=:outer_planet_inertia_kg_m2, outer_planet_mass=:outer_planet_mass_kg,
        outer_planet_radius=:outer_planet_radius_m)),
    ravigneaux_gear=(RavigneauxGear, (;
        rsl_ratio=:ring_large_sun_ratio, rss_ratio=:ring_small_sun_ratio, PLANETARY_GEAR_KEYS...,
        efficiency_lsp_TLU=:large_sun_planet_efficiency_table, efficiency_ssp_TLU=:small_sun_planet_efficiency_table,
        efficiency_rp_TLU=:ring_planet_efficiency_table, efficiency_pp_TLU=:planet_planet_efficiency_table,
        small_sun_inertia=:small_sun_inertia_kg_m2, large_sun_inertia=:large_sun_inertia_kg_m2,
        ring_inertia=:ring_inertia_kg_m2, carrier_inertia=:carrier_inertia_kg_m2,
        inner_carrier_radius=:inner_carrier_radius_m, outer_carrier_radius=:outer_carrier_radius_m,
        inner_planet_inertia=:inner_planet_inertia_kg_m2, inner_planet_mass=:inner_planet_mass_kg,
        outer_planet_inertia=:outer_planet_inertia_kg_m2, outer_planet_mass=:outer_planet_mass_kg)),
    rack_and_pinion=(RackAndPinion, (;
        param=:parameterization, radius=:radius_m, n_teeth=:teeth_count, x_tooth=:tooth_spacing_m,
        rack_direction_sign=:rack_direction, mu_visc_P=:pinion_viscous_N_m_s_rad, mu_visc_R=:rack_viscous_N_s_m,
        SYMMETRIC_GEAR_KEYS...)),
    worm_gear=(WormGear, WORM_GEAR_KEYS),
    leadscrew=(Leadscrew, (;
        GEAR_LOSS_KEYS..., Lead=:lead_m, helix_type=:thread_direction, friction_parameterization=:parameterization,
        lambda=:lead_angle_deg, alpha=:thread_half_angle_deg, fr_coeff=:friction_coefficient,
        eff_sn=:efficiency_sn, eff_ns=:efficiency_ns, efficiency_sn_TLU=:efficiency_sn_table,
        efficiency_ns_TLU=:efficiency_ns_table, mu_visc=:screw_viscous_N_m_s_rad)),
    cycloidal_drive=(CycloidalDrive, (;
        GEAR_LOSS_KEYS..., model_ring_rotation=:ring_rotation, n_cycloid=:cycloid_teeth, n_ring=:ring_teeth,
        eff_BF=:efficiency_bf, eff_FB=:efficiency_fb, efficiency_BF_TLU=:efficiency_bf_table,
        efficiency_FB_TLU=:efficiency_fb_table)),
    sun_planet_bevel=(SunPlanetBevel, (;
        SYMMETRIC_GEAR_KEYS..., ratio=:ratio, assembly_orientation=:orientation, mu_visc=:viscous_N_m_s_rad)),
    sun_planet_worm_gear=(SunPlanetWormGear, WORM_GEAR_KEYS),
    harmonic_drive=(HarmonicDrive, (;
        PLANETARY_GEAR_KEYS..., model_circular_spline_rotation=:ring_rotation, n_ellipse=:flexspline_teeth,
        n_circle=:circular_spline_teeth, efficiency_TLU=:efficiency_table, friction_model_cs_rotate=:friction_model,
        efficiency_wffr=:ring_rotation_efficiency, pwr_thr_wrfr=:ring_rotation_power_threshold_W,
        efficiency_wf_TLU=:wave_flex_efficiency_table, efficiency_rf_TLU=:ring_flex_efficiency_table,
        wave_generator_inertia=:wave_generator_inertia_kg_m2, flexspline_inertia=:flexspline_inertia_kg_m2,
        ring_inertia=:circular_spline_inertia_kg_m2, LOAD_GEAR_KEYS...)),
    differential=(Differential, (;
        PLANETARY_GEAR_KEYS..., driveshaft_location=:driveshaft_location, cd_ratio=:carrier_ratio,
        efficiency_ss_TLU=:sun_sun_efficiency_table, efficiency_cd_TLU=:carrier_drive_efficiency_table,
        sun_inertia=:sun_inertia_kg_m2, sun_radius=:sun_radius_m, carrier_inertia=:carrier_inertia_kg_m2,
        planet_inertia=:planet_inertia_kg_m2, planet_mass=:planet_mass_kg)),
    slider_crank=(SliderCrank, (
        crank=:crank_radius_m, rod=:rod_length_m, inertia=:crank_inertia_kg_m2, k=:slider_stiffness_N_m,
        b=:slider_damping_N_s_m, theta=:initial_angle_rad, w=:initial_velocity_rad_s)),
    rotational_free_end=(RotationalFreeEnd, (;)),
    translational_free_end=(TranslationalFreeEnd, (;)),
    thermal_mass=(ThermalMass, (mass=:mass_kg, sp_heat=:specific_heat_J_kg_K, T=:initial_temperature_K)),
    thermal_resistance=(ThermalResistance, (resistance=:resistance_K_W,)),
    conductive_heat_transfer=(ConductiveHeatTransfer, (
        thermal_type=:conductivity_type, wall_geometry=:geometry, area=:area_m2, thickness=:thickness_m,
        d_in=:inner_diameter_m, d_out=:outer_diameter_m, L=:length_m, th_cond=:conductivity_W_m_K,
        th_cond_min=:minimum_conductivity_W_m_K, temp_TLU=:table_temperatures_K,
        th_cond_TLU=:table_conductivities_W_m_K)),
    convective_heat_transfer=(ConvectiveHeatTransfer, (
        thermal_type=:coefficient_type, area=:area_m2, heat_tr_coeff=:coefficient_W_m2_K,
        min_heat_tr_coeff=:minimum_coefficient_W_m2_K)),
    radiative_heat_transfer=(RadiativeHeatTransfer, (area=:area_m2, rad_tr_coeff=:coefficient_W_m2_K4)),
    variable_thermal_resistance=(VariableThermalResistance, (R_min=:minimum_resistance_K_W,)),
    perfect_insulator=(PerfectInsulator, (;)),
    infinite_thermal_resistance=(InfiniteThermalResistance, (;)),
    heat_flow_rate_sensor=(HeatFlowRateSensor, (;)),
    temperature_sensor=(TemperatureSensor, (;)),
    heat_flow_rate_source=(HeatFlowRateSource, (heat_flow=:heat_flow_W,)),
    controlled_heat_flow_rate_source=(ControlledHeatFlowRateSource, (;)),
    temperature_source=(TemperatureSource, (temperature=:temperature_K,)),
    controlled_temperature_source=(ControlledTemperatureSource, (;)),
    fundamental_reluctance=(FundamentalReluctance, (R=:reluctance_1_H,)),
    reluctance=(Reluctance, (g=:gap_length_m, CSA=:area_m2, mur=:relative_permeability)),
    permanent_magnet=(PermanentMagnet, (
        a=:area_m2, l=:length_m, remanent_field_parameters=:parameterization, muR=:relative_permeability,
        bR=:remanent_flux_density_T, hC=:coercivity_A_m)),
    variable_reluctance=(VariableReluctance, (Xmin=:minimum_length_m, CSA=:area_m2, mur=:relative_permeability)),
    electromagnetic_converter=(ElectromagneticConverter, (Nw=:turns, phi=:initial_flux_Wb)),
    reluctance_force_actuator=(ReluctanceForceActuator, (
        x0=:initial_gap_m, xmin=:minimum_gap_m, CSA=:area_m2, mur=:relative_permeability,
        K_contact=:contact_stiffness_N_m, D_contact=:contact_damping_N_s_m)),
    mmf_source=(MMFSource, (mmf0=:mmf_A,)),
    controlled_mmf_source=(ControlledMMFSource, (;)),
    flux_source=(FluxSource, (PHI=:flux_Wb,)),
    controlled_flux_source=(ControlledFluxSource, (;)),
    flux_sensor=(FluxSensor, (;)),
    mmf_sensor=(MMFSensor, (;)),
    fundamental_friction_clutch=(fundamental_friction_clutch_from_case, (
        unidirectional=:unidirectional, initial_state_locked=:initial_state, thermal_port=:thermal_port,
        thermal_mass=:heat_capacity_J_K, temperature=:initial_temperature_K)),
    logic_controlled_clutch=(LogicControlledClutch, (
        t_friction=:kinetic_torque_N_m, t_locked=:static_torque_N_m, transition_model=:transition,
        transition_time_constant=:time_constant_s, initial_state_locked=:initial_state)),
    unidirectional_clutch=(UnidirectionalClutch, (
        transmission_direction=:direction, initial_state_locked=:initial_state)),
    loaded_contact_rotational_friction=(LoadedContactRotationalFriction, (
        geometry_model=:geometry, r_eff=:effective_radius_m, d_o=:outer_diameter_m, d_i=:inner_diameter_m,
        mu_static=:static_coefficient, mu_coulomb=:kinetic_coefficient, force_min=:threshold_force_N,
        mu_visc=:viscous_N_m_s_rad, initial_state_locked=:initial_state)),
    loaded_contact_translational_friction=(LoadedContactTranslationalFriction, (
        mu_static=:static_coefficient, mu_coulomb=:kinetic_coefficient, force_min=:threshold_force_N,
        mu_visc=:viscous_N_s_m, initial_state_locked=:initial_state)),
    disc_friction_clutch=(DiscFrictionClutch, (
        geometry_model=:geometry, r_eff=:effective_radius_m, d_o=:outer_diameter_m, d_i=:inner_diameter_m,
        nS=:surface_count, piston_area=:piston_area_m2, d_f=:derating_factor, pressure_min=:threshold_pressure_Pa,
        mu_static=:static_coefficient, mu_coulomb=:kinetic_coefficient, mu_visc=:viscous_N_m_s_rad,
        unidirectional=:unidirectional, initial_state_locked=:initial_state)),
    cone_clutch=(ConeClutch, (
        d_o=:outer_diameter_m, d_i=:inner_diameter_m, theta=:cone_half_angle_rad, shift_linkage=:shift_linkage,
        back_stop=:back_stop, ring_hub_gap=:ring_hub_gap_m, transl_stiffness=:stop_stiffness_N_m,
        transl_damping=:stop_damping_N_s_m, visc_fric_transl=:linkage_viscous_N_s_m, direction=:direction,
        mu_static=:static_coefficient, mu_coulomb=:kinetic_coefficient, force_min=:threshold_force_N,
        initial_state_locked=:initial_state, init_pos=:initial_position_m)),
    band_brake=(BandBrake, (
        r_drum=:drum_radius_m, phi_wrap=:wrap_angle_rad, mu=:friction_coefficient, mu_visc=:viscous_N_m_s_rad,
        w_thr=:threshold_velocity_rad_s)),
    double_shoe_brake=(DoubleShoeBrake, (
        r_drum=:drum_radius_m, r_act=:actuator_radius_m, r_pin=:pin_radius_m, theta_pin=:pin_angle_rad,
        theta_0=:shoe_start_angle_rad, theta_shoe=:shoe_end_angle_rad, mu=:friction_coefficient,
        mu_visc=:viscous_N_m_s_rad, w_thr=:threshold_velocity_rad_s)),
    disc_brake=(DiscBrake, (
        r_mean=:mean_radius_m, bore=:bore_diameter_m, n_pads=:pad_count, mu_static=:static_coefficient,
        mu_coulomb=:kinetic_coefficient, brkwy_vel=:breakaway_velocity_rad_s, visc_coef=:viscous_N_m_s_rad)),
    rotational_detent=(RotationalDetent, (
        parameterization=:parameterization, peak_torque=:peak_torque_N_m, width=:notch_width_rad,
        rel_phi_vector=:relative_angles_rad, torque_vector=:torques_N_m, phi0=:initial_angle_rad,
        interp_method=:interpolation, spacing_parameterization=:spacing, num_detents=:detent_count,
        spacing_vector=:centers_rad, mu_visc=:viscous_N_m_s_rad, friction_ratio=:friction_ratio,
        w_thr=:threshold_velocity_rad_s)),
    translational_detent=(TranslationalDetent, (
        parameterization=:parameterization, peak_force=:peak_force_N, width=:notch_width_m,
        rel_x_vector=:relative_positions_m, force_vector=:forces_N, init_pos=:initial_position_m,
        interp_method=:interpolation, mu_visc=:viscous_N_s_m, friction_ratio=:friction_ratio,
        v_thr=:threshold_velocity_m_s)),
    dog_clutch=(DogClutch, (
        shift_linkage_twomode=:linkage, w_threshold=:engagement_threshold_rad_s,
        ring_hub_gap=:ring_hub_gap_m, tooth_height=:tooth_height_m, engagement_overlap=:engagement_overlap_m)),
    synchronizer=(Synchronizer, (
        d_o=:outer_diameter_m, d_i=:inner_diameter_m, theta=:cone_half_angle_rad,
        mu_static=:static_coefficient, mu_coulomb=:kinetic_coefficient, force_min=:threshold_force_N,
        model=:dog_model, radius=:mean_radius_m, max_torque=:max_torque_N_m,
        w_threshold=:engagement_threshold_rad_s, n_teeth=:tooth_count,
        clutch_backlash=:backlash_rad, clutch_stiffness=:stiffness_N_m_rad, clutch_damping=:damping_N_m_s_rad,
        fric_coeff=:tooth_friction_coefficient,
        engaged_fric_transl=:engaged_viscous_N_s_m, disengaged_fric_transl=:disengaged_viscous_N_s_m,
        v_tol=:velocity_tolerance_m_s, f_tol=:force_tolerance_N,
        engagement_block_stiffness=:block_stiffness_N_m, engagement_block_damping=:block_damping_N_s_m,
        peak_force=:peak_force_N, width=:notch_width_m, detent_visc_fric_transl=:detent_viscous_N_s_m,
        friction_ratio=:friction_ratio, v_thr=:threshold_velocity_m_s,
        engagement_speed=:engagement_speed_rad_s, dog_clutch_ring_hub_gap=:dog_ring_hub_gap_m,
        engagement_overlap=:engagement_overlap_m, tooth_height=:tooth_height_m,
        cone_clutch_ring_hub_gap=:cone_ring_hub_gap_m,
        dog_clutch_transl_stiffness=:dog_stop_stiffness_N_m, cone_clutch_transl_stiffness=:cone_stop_stiffness_N_m,
        dog_clutch_transl_damping=:dog_stop_damping_N_s_m, cone_clutch_transl_damping=:cone_stop_damping_N_s_m,
        dog_clutch_visc_fric_transl=:dog_linkage_viscous_N_s_m,
        initial_state_locked=:initial_state,
        dog_clutch_init_pos=:dog_initial_position_m, cone_clutch_init_pos=:cone_initial_position_m,
        direction=:direction, back_stop=:back_stop, init_rel_angle=:initial_angle_rad)),
    double_sided_synchronizer=(DoubleSidedSynchronizer, (
        d_o=:outer_diameter_m, d_i=:inner_diameter_m, theta=:cone_half_angle_rad,
        mu_static=:static_coefficient, mu_coulomb=:kinetic_coefficient, force_min=:threshold_force_N,
        model=:dog_model, radius=:mean_radius_m, max_torque=:max_torque_N_m,
        w_threshold=:engagement_threshold_rad_s, n_teeth=:tooth_count,
        clutch_backlash=:backlash_rad, clutch_stiffness=:stiffness_N_m_rad, clutch_damping=:damping_N_m_s_rad,
        fric_coeff=:tooth_friction_coefficient,
        engaged_fric_transl=:engaged_viscous_N_s_m, disengaged_fric_transl=:disengaged_viscous_N_s_m,
        v_tol=:velocity_tolerance_m_s, f_tol=:force_tolerance_N,
        engagement_block_stiffness=:block_stiffness_N_m, engagement_block_damping=:block_damping_N_s_m,
        peak_force=:peak_force_N, width=:notch_width_m, detent_visc_fric_transl=:detent_viscous_N_s_m,
        friction_ratio=:friction_ratio, v_thr=:threshold_velocity_m_s,
        engagement_speed=:engagement_speed_rad_s, dog_clutch_ring_hub_gap=:dog_ring_hub_gap_m,
        engagement_overlap=:engagement_overlap_m, tooth_height=:tooth_height_m,
        cone_clutch_ring_hub_gap=:cone_ring_hub_gap_m,
        dog_clutch_transl_stiffness=:dog_stop_stiffness_N_m, cone_clutch_transl_stiffness=:cone_stop_stiffness_N_m,
        dog_clutch_transl_damping=:dog_stop_damping_N_s_m, cone_clutch_transl_damping=:cone_stop_damping_N_s_m,
        dog_clutch_visc_fric_transl=:dog_linkage_viscous_N_s_m,
        initial_state_locked=:initial_state,
        dog_clutch_init_pos=:dog_initial_position_m, cone_clutch_init_pos=:cone_initial_position_m,
        init_rel_angle_A=:initial_angle_a_rad, init_rel_angle_B=:initial_angle_b_rad)),
)

const REMANENT_FIELD_PARAMETERS = (brAndMu=:br_and_mu, brAndHc=:br_and_hc, muAndHc=:mu_and_hc)

const HARD_STOP_MODELS = (smooth=:smooth, fullundamped=:full_undamped, fulldamped=:full_damped, modechart=:impact)
const MOTION_SENSOR_REFERENCES = (difference=:difference, absolute=:absolute)
const ROTATIONAL_INTERFACE_PORTS = (Bab=:B, Fab=:F)
const TRANSLATIONAL_INTERFACE_PORTS = (Bpb=:B, Fpb=:F)
const GEAR_FRICTION_MODELS = (none=:none, constant=:constant, thermal=:temperature)
const GEAR_EFFICIENCY_MODELS = (off=:none, constant=:constant, loadDependent=:load_dependent,
    temperature=:temperature, temperatureLoad=:temperature_load)
const GEAR_THERMAL_PORT_OPTIONS = (omit=false, model=true)

# Simscape Dog Clutch의 `shift_linkage_twomode` (Two-mode의 논리 신호 또는 PS 위치)다.
const DOG_CLUTCH_LINKAGES = (logic=:logic, PS=:position)

# Simscape Dog Clutch의 `model`이 생성자와 키 표를 고른다 (다이오드의 `DIODE_MODELS`와 같은 방식).
# twomode는 Two-mode, backlash는 Dynamic with backlash, dynamicmodal은 Dynamic modal, clutch는 Friction clutch approximation이다.
# `model`을 적지 않으면 twomode다.
const DOG_CLUTCH_COMPONENTS = (
    twomode=(DogClutch, (
        shift_linkage_twomode=:linkage, w_threshold=:engagement_threshold_rad_s,
        ring_hub_gap=:ring_hub_gap_m, tooth_height=:tooth_height_m, engagement_overlap=:engagement_overlap_m)),
    backlash=(BacklashDogClutch, (
        shift_linkage=:shift_linkage, clutch_stiffness=:stiffness_N_m_rad, clutch_damping=:damping_N_m_s_rad,
        clutch_backlash=:backlash_rad, n_teeth=:tooth_count, ring_hub_gap=:ring_hub_gap_m,
        tooth_height=:tooth_height_m, engagement_overlap=:engagement_overlap_m, init_rel_angle=:initial_angle_rad,
        radius=:mean_radius_m, fric_coeff=:tooth_friction_coefficient, transl_stiffness=:stop_stiffness_N_m,
        transl_damping=:stop_damping_N_s_m, visc_fric_transl=:linkage_viscous_N_s_m, back_stop=:back_stop,
        engagement_velocity=:engagement_speed_rad_s, direction=:direction, init_pos=:initial_position_m)),
    dynamicmodal=(ModalDogClutch, (
        w_threshold=:engagement_threshold_rad_s, ring_hub_gap=:ring_hub_gap_m, tooth_height=:tooth_height_m,
        engagement_overlap=:engagement_overlap_m, back_stop=:back_stop, engaged_fric_transl=:engaged_viscous_N_s_m,
        disengaged_fric_transl=:disengaged_viscous_N_s_m, v_tol=:velocity_tolerance_m_s, f_tol=:force_tolerance_N,
        direction=:direction, engagement_block_stiffness=:block_stiffness_N_m,
        engagement_block_damping=:block_damping_N_s_m, init_pos=:initial_position_m)),
    clutch=(FrictionDogClutch, (
        shift_linkage=:shift_linkage, max_torque=:max_torque_N_m, radius=:mean_radius_m,
        ring_hub_gap=:ring_hub_gap_m, tooth_height=:tooth_height_m, engagement_overlap=:engagement_overlap_m,
        initial_state_engaged=:initial_engaged, back_stop=:back_stop, transl_stiffness=:stop_stiffness_N_m,
        transl_damping=:stop_damping_N_s_m, visc_fric_transl=:linkage_viscous_N_s_m,
        engagement_velocity=:engagement_speed_rad_s, direction=:direction, init_pos=:initial_position_m)),
)

const CLUTCH_TRANSITION_MODELS = (instant=:instant, timeConstant=:time_constant, scaled=:scaled)

# Simscape Synchronizer의 `model` (dog 모델)과 `initial_state_locked` (synchronizerIC)를 생성자 키워드 값으로 옮긴다.
# Double-Sided Synchronizer는 doubleSynchronizerIC의 다섯 값을 쓴다.
const SYNCHRONIZER_DOG_MODELS = (clutch=:clutch, backlash=:backlash, dynamicmodal=:dynamicmodal)
const SYNCHRONIZER_INITIAL_STATES = (unlocked=:unlocked, coneLocked=:cone_locked, locked=:locked)
const DOUBLE_SYNCHRONIZER_INITIAL_STATES = (lockedA=:locked_a, coneLockedA=:cone_locked_a, unlocked=:unlocked,
    coneLockedB=:cone_locked_b, lockedB=:locked_b)

# Simscape sdl.enum.directionality: 양방향이면 unidirectional = false, 한 방향이면 true.
const CLUTCH_DIRECTIONALITIES = (bidirectional=false, unidirectional=true)

const DIODE_MODELS = (
    piecewise_linear=(PiecewiseLinearDiode, (Vf=:forward_voltage_V, Ron=:on_resistance_Ohm, Goff=:off_conductance_S)),
    ideal=(ideal_diode, (;)),
    exponential=(ExponentialDiode, (IS=:saturation_current_A, N=:emission_coefficient, T=:temperature_K, cutoff=:reverse_cutoff)),
)

function case_entry(entries, name, label)
    if name isa String && hasproperty(entries, Symbol(name))
        return getproperty(entries, Symbol(name))
    end
    throw(ArgumentError("unknown $label $name; available: $(join(keys(entries), ", "))"))
end

function validate_case_keys(params, allowed)
    for name in sort!(collect(keys(params)))
        if Symbol(name) ∉ allowed
            throw(ArgumentError("unknown parameter $name; available: $(join(allowed, ", "))"))
        end
    end
    return nothing
end

function case_gear_efficiency_matrix(rows)
    if !isa(rows, AbstractVector) || !all(row -> row isa AbstractVector, rows)
        throw(ArgumentError("efficiency_TLU2 must be an array of rows with equal lengths"))
    end
    column_count = isempty(rows) ? 0 : length(first(rows))
    if any(row -> length(row) != column_count, rows)
        throw(ArgumentError("efficiency_TLU2 must be an array of rows with equal lengths"))
    end
    matrix = Matrix{Float64}(undef, length(rows), column_count)
    for (i, row) in enumerate(rows)
        for (column, value) in enumerate(row)
            matrix[i, column] = mechanism_parameter(value, "efficiency_TLU2 entry")
        end
    end
    return matrix
end

# 행의 배열로 쓴 물성표 (행 = 온도, 열 = 압력)를 행렬로 바꾼다.
function case_property_table(rows, name)
    column_count = length(first(rows))
    if any(row -> !isa(row, AbstractVector) || length(row) != column_count, rows)
        throw(ArgumentError("$name must be an array of rows with equal lengths"))
    end
    matrix = Matrix{Float64}(undef, length(rows), column_count)
    for (i, row) in enumerate(rows)
        for (column, value) in enumerate(row)
            if !isa(value, Real)
                throw(ArgumentError("$name entries must be real numbers"))
            end
            matrix[i, column] = value
        end
    end
    return matrix
end

"""
    LANE_COMPONENT_TYPES

라이브러리 작업 폴더 (`lib_*`)가 케이스 파일에 더하는 부품 표다. 키는 케이스 파일의 `type` 이름이다.
값은 (생성자, Simscape 이름 => 키워드 이름 대응, 문자열을 Symbol로 바꿀 키워드 모음)이다.
작업 폴더는 공통 표 `NETWORK_COMPONENT_TYPES`를 고치지 않고 `register_network_component!`로 등록한다.
"""
const LANE_COMPONENT_TYPES = Dict{String, Tuple{Any, NamedTuple, Tuple}}()

"""
    register_network_component!(kind, constructor, mapping; symbol_keywords=())

케이스 파일 부품 `type = kind`를 등록한다. `mapping`은 (케이스 키 = 생성자 키워드) 대응이다.
`symbol_keywords`에 든 키워드의 문자열 값은 Symbol로 바꿔 넘긴다. 같은 이름을 두 번 등록하거나
공통 표에 있는 이름을 쓰면 오류다. 작업 폴더의 `index.jl`이 모듈을 읽을 때 부른다.
"""
function register_network_component!(kind::AbstractString, constructor, mapping::NamedTuple;
        symbol_keywords=())
    if hasproperty(NETWORK_COMPONENT_TYPES, Symbol(kind))
        throw(ArgumentError("component type $kind is already in NETWORK_COMPONENT_TYPES"))
    end
    if haskey(LANE_COMPONENT_TYPES, kind)
        throw(ArgumentError("component type $kind is already registered"))
    end
    LANE_COMPONENT_TYPES[String(kind)] = (constructor, mapping, Tuple(symbol_keywords))
    return nothing
end

function lane_component_from_params(params, kind)
    constructor, mapping, symbol_keywords = LANE_COMPONENT_TYPES[kind]
    validate_case_keys(params, (:name, :type, :nodes, keys(mapping)...))
    keywords = Pair{Symbol, Any}[]
    for (key, keyword) in pairs(mapping)
        name = String(key)
        if !haskey(params, name)
            continue
        end
        value = params[name]
        if keyword in symbol_keywords
            if !isa(value, String)
                throw(ArgumentError("$name must be a string"))
            end
            value = Symbol(value)
        end
        push!(keywords, keyword => value)
    end
    return constructor(; keywords...)
end

function network_component_from_params(params; mixture=requests_moist_air_mixture(params))
    if mixture && get(params, "type", "") in MIXTURE_COMPONENT_KINDS
        return mixture_component_from_params(params)
    end
    params = without_mixture_keys(params)
    kind = NuriSystem.required(params, "type")
    if kind isa String && !hasproperty(NETWORK_COMPONENT_TYPES, Symbol(kind)) && haskey(LANE_COMPONENT_TYPES, kind)
        return lane_component_from_params(params, kind)
    end
    constructor, mapping = case_entry(NETWORK_COMPONENT_TYPES, kind, "type")
    metadata = (:name, :type, :nodes)
    if kind == "diode"
        model = get(params, "model", "piecewise_linear")
        constructor, mapping = case_entry(DIODE_MODELS, model, "diode model")
        metadata = (metadata..., :model)
    end
    if kind == "dog_clutch"
        model = get(params, "model", "twomode")
        constructor, mapping = case_entry(DOG_CLUTCH_COMPONENTS, model, "Dog Clutch model")
        metadata = (metadata..., :model)
    end
    validate_case_keys(params, (metadata..., keys(mapping)...))
    if constructor === SimpleGear
        enable_backlash = get(params, "enable_backlash", false)
        if enable_backlash isa Bool
            backlash_enabled = enable_backlash
        elseif isequal(enable_backlash, "true")
            backlash_enabled = true
        elseif isequal(enable_backlash, "false")
            backlash_enabled = false
        else
            throw(ArgumentError("enable_backlash must be true or false"))
        end
        if backlash_enabled
            constructor = SimpleGearBacklash
        end
    end
    # Bool 검사는 아래 키 반복에서 한다. 여기서는 Bool true일 때만 링 회전 마찰 키를 고른다.
    rotation_value = get(params, "model_circular_spline_rotation", false)
    harmonic_rotation = constructor === HarmonicDrive && rotation_value isa Bool && rotation_value
    loss_gear = constructor isa Type && constructor <: LossGear
    keywords = Pair{Symbol, Any}[]
    for (key, keyword) in pairs(mapping)
        name = String(key)
        if !haskey(params, name)
            continue
        end
        value = params[name]
        if constructor in (SimpleGear, SimpleGearBacklash)
            if key === :enable_backlash
                continue
            elseif key in (:hardstop_model, :backlash_distance, :r_base, :transition, :backlash_stiffness,
                    :backlash_damping, :coeff_rest, :v_tol, :f_tol, :tau, :x_backlash)
                if constructor === SimpleGearBacklash
                    if key === :hardstop_model
                        value = case_entry(HARD_STOP_MODELS, value, "hard stop model")
                    end
                    push!(keywords, keyword => value)
                end
                continue
            end
        end
        if keyword === :mu_visc
            if !isa(value, AbstractVector) || length(value) != 2
                throw(ArgumentError("mu_visc [N·m·s/rad] must be an array of two values [B, F]"))
            end
            push!(keywords, :base_viscous_N_m_s_rad => value[1])
            push!(keywords, :follower_viscous_N_m_s_rad => value[2])
        elseif keyword === :directional_gear_viscous
            if !isa(value, AbstractVector) || length(value) != 2
                throw(ArgumentError("mu_visc must be an array of two values"))
            end
            if constructor === WormGear
                push!(keywords, :worm_viscous_N_m_s_rad => value[1])
                push!(keywords, :gear_viscous_N_m_s_rad => value[2])
            else
                push!(keywords, :worm_carrier_viscous_N_m_s_rad => value[1])
                push!(keywords, :sun_carrier_viscous_N_m_s_rad => value[2])
            end
        elseif key === :mu_visc && constructor in (HarmonicDrive, Differential)
            if !isa(value, AbstractVector) || length(value) != 2
                throw(ArgumentError("mu_visc must be an array of two values"))
            end
            push!(keywords, keyword => value)
        elseif loss_gear && key in (:thermal_mass, :temperature)
            # 열 질량은 열 포트가 있는 기어에만 연결한다.
            continue
        elseif constructor in (ThermalLiquidSettingsTL, TwoPhaseFluidProperties2P) && value isa AbstractVector &&
                !isempty(value) &&
                first(value) isa AbstractVector
            push!(keywords, keyword => case_property_table(value, name))
        elseif key === :efficiency_TLU2
            push!(keywords, keyword => case_gear_efficiency_matrix(value))
        elseif constructor === SimpleGearVariableEfficiency && key === :thermal_port
            push!(keywords, keyword => case_entry(GEAR_THERMAL_PORT_OPTIONS, value, "thermal port option"))
        elseif key === :remanent_field_parameters
            push!(keywords, keyword => case_entry(REMANENT_FIELD_PARAMETERS, value, name))
        elseif keyword === :friction_model
            if constructor === HarmonicDrive && harmonic_rotation != (key === :friction_model_cs_rotate)
                continue
            end
            if constructor in (SimpleGear, SimpleGearBacklash) || (constructor === HarmonicDrive && !harmonic_rotation)
                push!(keywords, keyword => case_entry(GEAR_EFFICIENCY_MODELS, value, "gear efficiency model"))
            else
                push!(keywords, keyword => case_entry(GEAR_FRICTION_MODELS, value, "gear friction model"))
            end
        elseif key in (:model_inertia, :model_ring_rotation, :model_circular_spline_rotation,
                :velocity_port, :angle_port, :position_port, :wrap_angle)
            if !isa(value, Bool)
                throw(ArgumentError("$name must be a boolean"))
            end
            push!(keywords, keyword => value)
        elseif constructor in (RotationalMotionSensorAB, TranslationalMotionSensorPB) && key === :reference
            push!(keywords, keyword => case_entry(MOTION_SENSOR_REFERENCES, value, "motion sensor reference"))
        elseif constructor === RotationalInterfaceAB && key === :angle_based_port
            push!(keywords, keyword => case_entry(ROTATIONAL_INTERFACE_PORTS, value, "angle-based port"))
        elseif constructor === TranslationalInterfacePB && key === :position_based_port
            push!(keywords, keyword => case_entry(TRANSLATIONAL_INTERFACE_PORTS, value, "position-based port"))
        elseif constructor === DogClutch && key === :shift_linkage_twomode
            push!(keywords, keyword => case_entry(DOG_CLUTCH_LINKAGES, value, "Dog Clutch linkage"))
        elseif constructor === Synchronizer && key === :initial_state_locked
            push!(keywords, keyword => case_entry(SYNCHRONIZER_INITIAL_STATES, value, "Synchronizer initial state"))
        elseif constructor === DoubleSidedSynchronizer && key === :initial_state_locked
            push!(keywords, keyword => case_entry(DOUBLE_SYNCHRONIZER_INITIAL_STATES, value,
                "Double-Sided Synchronizer initial state"))
        elseif constructor in (Synchronizer, DoubleSidedSynchronizer) && key === :model
            push!(keywords, keyword => case_entry(SYNCHRONIZER_DOG_MODELS, value, "Synchronizer model"))
        elseif key === :model && constructor in (TranslationalHardStop, RotationalHardStop,
                TranslationalHardStopPB, RotationalHardStopAB)
            push!(keywords, keyword => case_entry(HARD_STOP_MODELS, value, "hard stop model"))
        elseif key === :transition_model
            push!(keywords, keyword => case_entry(CLUTCH_TRANSITION_MODELS, value, "transition model"))
        elseif constructor === DiscFrictionClutch && keyword === :unidirectional
            push!(keywords, keyword => case_entry(CLUTCH_DIRECTIONALITIES, value, "directionality"))
        elseif constructor === SaturationPropertiesSensor2P && keyword in (:temperature_measure, :pressure_measure)
            # 포화 센서의 온도·압력 측정은 논리값이다 (다른 블록의 pressure_measure는 선택 문자열이다).
            push!(keywords, keyword => value)
        elseif keyword in (:orientation, :output_direction, :parameterization, :rack_direction,
                :conductivity_type, :geometry, :coefficient_type, :direction, :initial_state, :shift_linkage,
                :interpolation, :spacing, :thread_direction, :driveshaft_location, :bulk_modulus_model, :pressure_spec,
                :cross_section_geometry, :restriction_type, :pressure_loss_model, :source_type, :flow_type,
                :pressure_measure, :sensor_type,
                :displacement_spec, :rotation_spec, :environment_spec, :laminar_spec, :chamber_specification,
                :wall_type, :cross_section, :power_spec, :volumetric_flow_conditions, :temperature_spec,
                :humidity_spec, :trace_gas_spec, :enthalpy_reference, :measurement_basis, :moisture_trace_gas_source,
                :moisture_source_spec, :moisture_temperature_spec, :trace_gas_temperature_spec, :energy_spec,
                :density_measure, :vapor_fraction_spec, :gas_model, :thermal_port) ||
                (constructor === SaturationPropertiesSensor2P && key === :energy_measure) ||
                (constructor in (PressureTemperatureSensorTL, PressureTemperatureSensorG, PressureTemperatureSensorMA,
                    PressureInternalEnergySensor2P) &&
                 key === :reference)
            if !isa(value, String)
                throw(ArgumentError("$name must be a string"))
            end
            push!(keywords, keyword => Symbol(value))
        else
            push!(keywords, keyword => value)
        end
    end
    component = constructor(; keywords...)
    if loss_gear && gear_has_heat(component)
        return ThermalGear(component; thermal_mass_J_K=get(params, "thermal_mass", 50),
            initial_temperature_K=get(params, "temperature", 300))
    end
    return component
end

# 입력이 있는 모든 부품에 줄 수 있는 키다. input_filter [s]는 입력을 1차 필터에 통과시킨다.
# input_values는 입력 신호 대신 쓰는 일정한 값이다 (SI). 그러면 부품에 입력 포트가 없다.
const INPUT_WRAPPER_KEYS = ("input_filter", "input_values")

function filtered_component_from_params(params; mixture=requests_moist_air_mixture(params))
    keys_given = filter(key -> haskey(params, key), INPUT_WRAPPER_KEYS)
    if isempty(keys_given)
        return network_component_from_params(params; mixture)
    elseif length(keys_given) > 1
        throw(ArgumentError("input_filter and input_values cannot be used together"))
    end
    key = only(keys_given)
    component = network_component_from_params(filter(entry -> first(entry) != key, params); mixture)
    if !isa(component, Component)
        throw(ArgumentError("$key does not support composite components"))
    end
    return key == "input_filter" ? FilteredInputs(component, params[key]) : FixedInputs(component, params[key])
end

# input_nodes와 output_nodes는 신호 번호의 차례로 적은 절점 이름이다. 빈 이름은 절점이 아니라 블록의 신호로 남는다.
const SIGNAL_NODE_KEYS = ("input_nodes", "output_nodes")
without_signal_nodes(params) = filter(entry -> first(entry) ∉ SIGNAL_NODE_KEYS, params)

function signal_node_entries(params, key)
    names = get(params, key, String[])
    if !isa(names, AbstractVector) || !all(name -> name isa String, names)
        throw(ArgumentError("$key must be an array of node names"))
    end
    ports = findall(!isempty, names)
    return ports, names[ports]
end

function physical_network_from_params(params)
    validate_case_keys(params, (:name, :type, :component, :linear_solver))
    linear_solver = get(params, "linear_solver", "auto")
    if !isa(linear_solver, String)
        throw(ArgumentError("linear_solver must be a string"))
    end
    block_name = NuriSystem.required(params, "name")
    network = PhysicalNetwork()
    # 습공기 부품 하나라도 미량 기체나 물방울을 켜면 회로망의 습공기 부품을 모두 혼합 습공기로 만든다.
    mixture = any(requests_moist_air_mixture, get(params, "component", []))
    for component_params in get(params, "component", [])
        name = get(component_params, "name", "?")
        try
            name = NuriSystem.required(component_params, "name")
            nodes = NuriSystem.required(component_params, "nodes")
            if !isa(nodes, AbstractVector)
                throw(ArgumentError("nodes must be an array"))
            end
            if !all(node -> node isa String, nodes)
                throw(ArgumentError("nodes must contain names"))
            end
            component = filtered_component_from_params(without_signal_nodes(component_params); mixture)
            input_ports, input_nodes = signal_node_entries(component_params, "input_nodes")
            output_ports, output_nodes = signal_node_entries(component_params, "output_nodes")
            if !isempty(input_ports) || !isempty(output_ports)
                component = SignalPorts(component, input_ports, output_ports)
            end
            add_component!(network, name, component, nodes..., input_nodes..., output_nodes...)
        catch error
            if error isa ArgumentError
                throw(ArgumentError("block $block_name component $name: $(error.msg)"))
            end
            rethrow()
        end
    end
    return NetworkBlock(network; linear_solver=Symbol(linear_solver))
end

function __init__()
    NuriSystem.register_block_type!("electrical_network", physical_network_from_params)
    NuriSystem.register_block_type!("physical_network", physical_network_from_params)
end
