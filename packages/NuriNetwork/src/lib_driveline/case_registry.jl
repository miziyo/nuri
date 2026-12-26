# 작업 214: lib_driveline 부품을 케이스 파일 (CLI) 부품 type으로 등록한다.
# 케이스 키는 Simscape 내부 매개변수 이름이다. 값은 SI 단위로 쓴다 (Simscape 표시 단위가 mm, kW, rpm, deg여도
# 케이스 값은 키워드 이름의 단위를 따른다). 표 곡선 객체를 받는 부품, 생성 함수로 회로망을 만드는 변속기,
# NuriSystem 블록인 SI 실린더와 조립 엔진은 등록하지 않는다.

# 스프링·감쇠기
register_network_component!("nonlinear_rotational_spring", NonlinearRotationalSpring,
    (; parameterization=:parameterization, coefficient_vector=:coefficients,
        compression_coefficient_vector=:compression_coefficients, deformation_vector=:deformation_rad,
        torque_vector=:torque_N_m, extrap_method=:extrapolation, theta=:initial_deformation_rad);
    symbol_keywords=(:parameterization, :extrapolation))
register_network_component!("nonlinear_translational_spring", NonlinearTranslationalSpring,
    (; parameterization=:parameterization, coefficient_vector=:coefficients,
        compression_coefficient_vector=:compression_coefficients, deformation_vector=:deformation_m,
        force_vector=:force_N, extrap_method=:extrapolation, x=:initial_deformation_m);
    symbol_keywords=(:parameterization, :extrapolation))
register_network_component!("nonlinear_rotational_damper", NonlinearRotationalDamper,
    (; parameterization=:parameterization, coefficient_vector=:coefficients,
        negative_coefficient_vector=:negative_coefficients, angular_velocity_vector=:velocity_rad_s,
        torque_vector=:torque_N_m, extrap_method=:extrapolation);
    symbol_keywords=(:parameterization, :extrapolation))
register_network_component!("nonlinear_translational_damper", NonlinearTranslationalDamper,
    (; parameterization=:parameterization, coefficient_vector=:coefficients,
        contraction_coefficient_vector=:negative_coefficients, velocity_vector=:velocity_m_s, force_vector=:force_N,
        extrap_method=:extrapolation);
    symbol_keywords=(:parameterization, :extrapolation))
register_network_component!("variable_rotational_spring", VariableRotationalSpring,
    (; Kmin=:minimum_stiffness_N_m_rad, theta=:initial_deformation_rad))
register_network_component!("variable_translational_spring", VariableTranslationalSpring,
    (; Kmin=:minimum_stiffness_N_m, x=:initial_deformation_m))
register_network_component!("variable_rotational_damper", VariableRotationalDamper,
    (; Bmin=:minimum_damping_N_m_s_rad))
register_network_component!("variable_translational_damper", VariableTranslationalDamper,
    (; Bmin=:minimum_damping_N_s_m))
register_network_component!("torsional_spring_damper", TorsionalSpringDamper,
    (; k=:stiffness_N_m_rad, mu_visc=:damping_N_m_s_rad, trq_coulomb=:coulomb_torque_N_m,
        static_kinetic_ratio=:static_kinetic_ratio, model_hardstop=:hard_stop, upper_bound=:upper_bound_rad,
        lower_bound=:lower_bound_rad, hardstop_model=:stop_model, k_endstop=:stop_stiffness_N_m_rad,
        D_endstop=:stop_damping_N_m_s_rad, transition=:transition_rad, coeff_rest=:restitution,
        w_tol_hardstop=:stop_velocity_tolerance_rad_s, trq_tol=:stop_torque_tolerance_N_m,
        x0=:initial_deflection_rad);
    symbol_keywords=(:stop_model,))
register_network_component!("shock_absorber", ShockAbsorber,
    (; k=:stiffness_N_m, mu_visc=:damping_N_s_m, frc_coulomb=:coulomb_force_N,
        static_kinetic_ratio=:static_kinetic_ratio, model_hardstop=:hard_stop, upper_bound=:upper_bound_m,
        lower_bound=:lower_bound_m, hardstop_model=:stop_model, k_endstop=:stop_stiffness_N_m,
        D_endstop=:stop_damping_N_s_m, transition=:transition_m, coeff_rest=:restitution,
        v_tol_hardstop=:stop_velocity_tolerance_m_s, f_tol=:stop_force_tolerance_N, x0=:initial_deformation_m);
    symbol_keywords=(:stop_model,))
register_network_component!("air_spring", AirSpring,
    (; height_vector=:height_breakpoints_m, load_vector=:load_N, damping_vector=:damping_N_s_m,
        height=:initial_height_m))

# 원천·센서
register_network_component!("sinusoidal_torque_source", SinusoidalTorqueSource,
    (; offset=:bias_N_m, amplitude=:amplitude_N_m, phase_shift=:phase_rad, frequency=:frequency_Hz))
register_network_component!("sinusoidal_force_source", SinusoidalForceSource,
    (; offset=:bias_N, amplitude=:amplitude_N, phase_shift=:phase_rad, frequency=:frequency_Hz))
register_network_component!("sinusoidal_rotational_velocity_source", SinusoidalRotationalVelocitySource,
    (; offset=:bias_rad_s, amplitude=:amplitude_rad_s, phase_shift=:phase_rad, frequency=:frequency_Hz))
register_network_component!("sinusoidal_translational_velocity_source", SinusoidalTranslationalVelocitySource,
    (; offset=:bias_m_s, amplitude=:amplitude_m_s, phase_shift=:phase_rad, frequency=:frequency_Hz))
register_network_component!("rotational_power_sensor", RotationalPowerSensor, (;))
register_network_component!("translational_power_sensor", TranslationalPowerSensor, (;))

# 연결·구동
register_network_component!("transmission", GearTransmission,
    (; gear_ratios=:gear_ratios, reverse_ratio=:reverse_ratio, t_friction=:slip_torque_N_m,
        t_locked=:locked_torque_N_m, friction_model=:friction_model, efficiency=:efficiency,
        efficiency_tlu=:gear_efficiencies, reverse_efficiency=:reverse_efficiency, pwr_thr=:power_threshold_W,
        mu_visc=:viscous_N_m_s_rad);
    symbol_keywords=(:friction_model,))
register_network_component!("variable_ratio_transmission", VariableRatioTransmission,
    (; ratio_thr=:ratio_threshold, kp=:stiffness_N_m_rad, kv=:damping_N_m_s_rad,
        initial_deflection=:initial_deflection_rad, efficiency=:efficiency, pwr_thr=:power_threshold_W,
        mu_visc=:viscous_N_m_s_rad))
register_network_component!("universal_joint", UniversalJoint,
    (; Amax=:maximum_bend_angle_rad, thetaB0=:initial_angle_rad, k=:stiffness_N_m_rad, b=:damping_N_m_s_rad,
        t0=:initial_torque_N_m))
register_network_component!("torque_converter", torque_converter_from_case,
    (; SR_drive_tlu=:speed_ratio, TR_drive_tlu=:torque_ratio, CF_drive_tlu=:drive_capacity_N_m_rpm2,
        SR_coast_tlu=:coast_speed_ratio, CF_coast_tlu=:coast_capacity_N_m_rpm2, delta_w=:speed_band_rpm,
        coast_mode_modeling=:coast_model, n_vector=:continuous_speed_ratio, trq_vector=:continuous_torque_ratio,
        cf_vector=:capacity_factor, extrap_method=:extrapolation);
    symbol_keywords=(:coast_model, :extrapolation))
register_network_component!("flexible_shaft", FlexibleShaft,
    (; shaft_inertia=:inertia_kg_m2, shaft_stiffness=:stiffness_N_m_rad, mu_visc=:damping_N_m_s_rad,
        n_segments=:segments))
register_network_component!("limited_slip_differential", LimitedSlipDifferential,
    (; cd_ratio=:carrier_ratio, driveshaft_location=:driveshaft_location, friction_model=:friction_model,
        efficiency=:efficiency, pwr_thr=:power_threshold_W, mu_visc=:viscous_N_m_s_rad, nS=:surface_count,
        r_eff=:effective_radius_m, force_preload=:preload_force_N, mu_static=:static_coefficient,
        mu_w_vector=:slip_speeds_rad_s, mu_coulomb_vector=:kinetic_coefficients);
    symbol_keywords=(:driveshaft_location, :friction_model))
register_network_component!("chain_drive", ChainDrive,
    (; chain_model=:model, radius_a=:radius_a_m, radius_b=:radius_b_m, slack=:slack_m, k_chain=:stiffness_N_m,
        mu_visc_chain=:damping_N_s_m, mu_visc_a=:damping_a_N_m_s_rad, mu_visc_b=:damping_b_N_m_s_rad);
    symbol_keywords=(:model,))
register_network_component!("belt_drive", BeltDrive,
    (; drive_type=:drive_type, r_pulley_A=:radius_a_m, r_pulley_B=:radius_b_m, b_pulley_A=:damping_a_N_m_s_rad,
        b_pulley_B=:damping_b_N_m_s_rad, model_inertia_A=:inertia, pulley_inertia_A=:inertia_a_kg_m2,
        pulley_inertia_B=:inertia_b_kg_m2);
    symbol_keywords=(:drive_type,))
register_network_component!("belt_pulley", belt_pulley_from_case,
    (; r_pulley=:radius_m, belt_direction=:direction, b_pulley=:damping_N_m_s_rad, friction_model=:friction,
        mu=:friction_coefficient, mu_static=:static_coefficient, mu_kinetic=:kinetic_coefficient, phi_wrap=:wrap_angle_deg,
        v_thr=:velocity_threshold_m_s, linear_density=:linear_density_kg_m, model_inertia=:inertia,
        pulley_inertia=:inertia_kg_m2, initial_velocity=:initial_velocity_rad_s, pulley_moveable=:center_moves,
        pulley_mass=:pulley_mass_kg, initial_vel=:initial_center_m_s);
    symbol_keywords=(:direction, :friction))
register_network_component!("cable", Cable,
    (; stiffness=:stiffness_N_m, damping=:damping_N_s_m, s=:initial_elongation_m))
register_network_component!("rope_drum", RopeDrum,
    (; r_drum=:radius_m, windup=:windup, b_drum=:damping_N_m_s_rad, model_inertia=:inertia,
        inertia=:inertia_kg_m2, initial_velocity=:initial_velocity_rad_s);
    symbol_keywords=(:windup,))
register_network_component!("rod", Rod,
    (; parameterization=:parameterization, stiffness=:stiffness_N_m, mass=:mass_kg, length=:length_m,
        diameter_outer=:outer_diameter_m, diameter_inner=:inner_diameter_m, density=:density_kg_m3,
        Youngs_modulus=:youngs_modulus_Pa, damping_ratio=:damping_ratio, n_segments=:segments,
        mu_visc=:end_damping_N_s_m, initial_velocity=:initial_velocity_m_s);
    symbol_keywords=(:parameterization,))

# 하중·차량·타이어
register_network_component!("variable_inertia", VariableInertia,
    (; minimum_inertia=:minimum_inertia_kg_m2, L=:initial_momentum_N_m_s))
register_network_component!("variable_mass", VariableMass,
    (; minimum_mass=:minimum_mass_kg, p=:initial_momentum_N_s))
register_network_component!("unbalanced_load", UnbalancedLoad,
    (; parameterization=:parameterization, inertia=:inertia_kg_m2, mass=:mass_kg, r_axis=:axis_offset_m,
        r_rotation=:rotation_radius_m, r_inline=:inline_radius_m, r_perp=:perpendicular_radius_m,
        init_angle=:initial_angle_rad, init_momentum=:initial_momentum_N_m_s);
    symbol_keywords=(:parameterization,))
register_network_component!("rolling_resistance", RollingResistance,
    (; model=:model, coeff=:coefficient, v_thr=:velocity_threshold_m_s, p_tire=:pressure_Pa,
        alpha=:pressure_exponent, beta=:load_exponent);
    symbol_keywords=(:model,))
register_network_component!("road_profile", RoadProfile,
    (; x_f=:front_distance_m, x_r=:rear_distance_m, x_height_vector=:positions_m, height_vector=:heights_m,
        x=:initial_position_m))
register_network_component!("longitudinal_vehicle", LongitudinalVehicle,
    (; M_vehicle=:mass_kg, R_tireroll=:wheel_radius_m, C_tireroll=:rolling_coefficient, C_airdrag=:drag_coefficient,
        A_front=:frontal_area_m2, air_density=:air_density_kg_m3, g=:gravity_m_s2, V_1=:velocity_threshold_m_s,
        w_1=:speed_threshold_rad_s, w=:initial_speed_rad_s, vehParamType=:resistance_model, A_rl=:resistance_N,
        B_rl=:resistance_slope_N_s_m, C_rl=:resistance_square_N_s2_m2, SlopeInputType=:slope_input,
        ShowGOut=:acceleration_output);
    symbol_keywords=(:resistance_model, :slope_input))
register_network_component!("vehicle_body", VehicleBody,
    (; mass=:mass_kg, x_f=:front_distance_m, x_r=:rear_distance_m, y_c=:cg_height_m, n_w=:wheels_per_axle,
        area=:frontal_area_m2, Cd=:drag_coefficient, rho=:air_density_kg_m3, g=:gravity_m_s2,
        model_pitch=:pitch, inertia=:pitch_inertia_kg_m2, k_f=:front_stiffness_N_m, b_f=:front_damping_N_s_m,
        k_r=:rear_stiffness_N_m, b_r=:rear_damping_N_s_m, v=:initial_velocity_m_s))
register_network_component!("three_axle_vehicle_body", ThreeAxleVehicleBody,
    (; mass=:mass_kg, n_w=:wheels_per_axle, L_cg=:cg_distance_m, L_m=:middle_distance_m, L_r=:rear_distance_m,
        y_c=:cg_height_m, inertia=:pitch_inertia_kg_m2, area=:frontal_area_m2, Cd=:drag_coefficient,
        rho=:air_density_kg_m3, g=:gravity_m_s2, k_f=:stiffness_N_m, b_f=:damping_N_s_m,
        v=:initial_velocity_m_s, initial_incline=:initial_incline_rad, initial_traction=:initial_traction_N))
register_network_component!("tire_magic_formula", tire_magic_formula_from_case,
    (; parameterization=:parameterization, F_z1=:normal_force_N, F_x1=:peak_force_N, kappa1=:peak_slip_percent,
        B_m=:stiffness_factor, C_m=:shape_factor, D_m=:peak_factor, E_m=:curvature_factor, fz0=:nominal_load_N,
        p_Cx=:load_shape, p_Dx=:load_peak, p_Ex=:load_curvature, p_Kx=:load_stiffness, p_Hx=:load_slip_shift,
        p_Vx=:load_force_shift, r_e=:radius_m, model_resistance=:rolling_resistance, coeff=:rolling_coefficient,
        v_thr=:resistance_velocity_m_s, model_compliance=:compliance, stiffness=:stiffness_N_m, damping=:damping_N_s_m,
        model_inertia=:inertia, inertia=:inertia_kg_m2, initial_velocity=:initial_velocity_rad_s, vxlow=:low_speed_m_s,
        v_tr_thr=:transition_m_s, kpumin=:slip_min, kpumax=:slip_max, rolling_radius_model=:radius_model,
        r_0=:free_radius_m, breff=:radius_stiffness_factor, dreff=:radius_peak_factor, freff=:radius_load_factor,
        q_re0=:radius_factor, q_v1=:radius_growth, longvl=:nominal_velocity_m_s, cz=:vertical_stiffness_N_m,
        resistance_model=:resistance_model, p_tire=:pressure_Pa, p_tire0=:nominal_pressure_Pa,
        fz0_resistance=:resistance_nominal_load_N, q_Sy=:resistance_coefficients);
    symbol_keywords=(:parameterization, :radius_model, :resistance_model))
register_network_component!("tire_simple", TireSimple,
    (; r_tire=:radius_m, model_compliance=:compliance, stiffness=:stiffness_N_m, damping=:damping_N_s_m,
        model_inertia=:inertia, tire_inertia=:inertia_kg_m2, initial_velocity=:initial_velocity_rad_s))

# 엔진·전동기·전지
register_network_component!("generic_engine", generic_engine_from_case,
    (; P_max=:maximum_power_W, w_P_max=:speed_at_maximum_power_rad_s, w_max=:maximum_speed_rad_s,
        w_min=:stall_speed_rad_s, w_thr=:stall_threshold_rad_s, engine_type=:engine_type, model_time_constant=:throttle_lag,
        time_constant=:lag_time_constant_s, initial_normalized_throttle=:initial_throttle, idle_speed=:idle_control,
        idle_speed_reference=:idle_speed_rad_s, tau_controller=:idle_time_constant_s, idle_w_thr=:idle_threshold_rad_s,
        redline=:redline_control, redline_speed=:redline_speed_rad_s, tau_redline=:redline_time_constant_s,
        redline_w_thr=:redline_threshold_rad_s, model_inertia=:inertia, inertia=:inertia_kg_m2,
        initial_velocity=:initial_velocity_rad_s, fc_model=:fuel_model, fc_per_rev=:fuel_per_revolution_kg,
        fc_w_tab=:fuel_speeds_rad_s, fc_trq_tab=:fuel_torques_N_m, fc_tab=:fuel_rate_kg_s, bmep_tab=:fuel_pressures_Pa,
        bsfc_tab=:specific_fuel_kg_J, displaced_volume=:displaced_volume_m3, rev_per_cycle=:revolutions_per_cycle);
    symbol_keywords=(:engine_type, :fuel_model))
register_network_component!("motor_drive", MotorDrive,
    (; torque_max=:maximum_torque_N_m, power_max=:maximum_power_W, Tc=:time_constant_s, eff=:efficiency,
        w_eff=:efficiency_speed_rpm, T_eff=:efficiency_torque_N_m))
register_network_component!("battery_system_level", system_level_battery_from_case,
    (; Vnom=:nominal_voltage_V, R1=:internal_resistance_Ohm, prm_AH=:capacity, AH=:rated_capacity_Ah,
        V1=:measured_voltage_V, AH1=:measured_charge_Ah, charge=:initial_charge_Ah,
        thermal_port=:thermal_port, thermal_mass=:heat_capacity_J_K, temperature=:initial_temperature_K);
    symbol_keywords=(:capacity, :thermal_port))
register_network_component!("crankshaft", Crankshaft,
    (; numCyls=:cylinders, ca0=:initial_angle_deg, twoCylSADiff=:two_cylinder_offset_deg,
        w_thr=:speed_threshold_rad_s))
register_network_component!("piston", Piston,
    (; bore=:bore_m, stroke=:stroke_m, rod=:rod_length_m, angle_vector=:angle_breakpoints_deg,
        pressure_vector=:pressure_values_bar, mu_visc=:viscous_friction_N_m_s_rad, theta_offset=:offset_deg,
        theta_init=:initial_angle_deg))
register_network_component!("piston_engine", PistonEngine,
    (; piston_num=:pistons, theta_offset_vector=:offsets_deg, bore=:bore_m, stroke=:stroke_m,
        rod=:rod_length_m, angle_vector=:angle_breakpoints_deg, pressure_vector=:pressure_values_bar,
        mu_visc=:viscous_friction_N_m_s_rad, theta_init=:initial_angle_deg))
register_network_component!("air_intake", AirIntake,
    (; R_air=:gas_constant_J_kg_K, kappa=:heat_ratio, P_amb=:ambient_pressure_Pa, T_amb=:ambient_temperature_K,
        thr_rest=:rest_angle_deg, D_plate=:plate_diameter_m, S_leak=:leakage_area_m2, V_im=:manifold_volume_m3,
        V_displ=:displacement_m3, c_thr=:throttle_time_constant_s, Pim=:initial_pressure_Pa))
register_network_component!("exhaust_manifold_thermal", ExhaustManifoldThermal,
    (; numPorts=:inputs, T_amb=:ambient_temperature_K, S_exh=:area_m2, M_exh=:mass_kg,
        C_exh=:specific_heat_J_kg_K, k_gas=:gas_time_constant_s, h_convection=:convection_W_m2_K,
        k_radiation=:radiation_factor, sigma=:stefan_boltzmann))
register_network_component!("ignition_trigger", IgnitionTrigger, (; numCyls=:cylinders))
register_network_component!("bearing", Bearing,
    (; bearingType=:bearing_type, radius=:radius_m, loadType=:load, load=:load_N, frictionType=:friction,
        f_coeff=:friction_coefficient, N_TLU=:speed_breakpoints_rpm, f_coeff_TLU=:friction_values,
        w_thr=:speed_threshold_rev_s, F_thr=:force_threshold_N, length=:journal_length_m, mu=:oil_viscosity_Pa_s,
        visc_coeff_min=:minimum_friction, bearingModulus=:hersey_scale_rev);
    symbol_keywords=(:bearing_type, :load, :friction))
register_network_component!("wind_turbine", WindTurbine,
    (; R_rotor=:rotor_radius_m, rho_air=:air_density_kg_m3, lambda_TLU=:tip_speed_ratio,
        Cp_TLU=:power_coefficient))
register_network_component!("aerodynamic_propeller", AerodynamicPropeller,
    (; parameterization=:parameterization, direction=:direction, D=:diameter_m, rho=:density_kg_m3, J_TLU=:advance_ratio,
        kt_TLU_1D=:thrust_coefficient, kp_TLU_1D=:power_coefficient, kt_const=:thrust_constant, kp_const=:power_constant,
        kt_poly_fixed=:thrust_polynomial, kp_poly_fixed=:power_polynomial, beta_TLU=:advance_angle_rad,
        Ct_TLU_1D=:thrust_star, Cq_TLU_1D=:torque_star, extrap_method=:extrapolation, n_thr=:speed_threshold_rev_s,
        reference_port=:reference_port);
    symbol_keywords=(:parameterization, :direction, :extrapolation))
register_network_component!("marine_propeller", MarinePropeller,
    (; parameterization=:parameterization, direction=:direction, D=:diameter_m, rho=:density_kg_m3, J_tab_TLU=:advance_ratio,
        kt_tab_fixed=:thrust_coefficient, kq_tab_fixed=:torque_coefficient, kt_const=:thrust_constant,
        kq_const=:torque_constant, kt_poly_fixed=:thrust_polynomial, kq_poly_fixed=:torque_polynomial,
        beta_TLU=:advance_angle_rad, Ct_TLU_1D=:thrust_star, Cq_TLU_1D=:torque_star, extrap_method=:extrapolation,
        n_thr=:speed_threshold_rev_s, wake_fraction=:wake_fraction, reference_port=:reference_port);
    symbol_keywords=(:parameterization, :direction, :extrapolation))

# 잡음 원천 4종 (작업 218): Simscape처럼 첫 입력이 스펙트럼 밀도 P다. repeatability는 받지 않고 user_seed를
# 늘 씨앗으로 쓴다 (같은 씨앗이면 같은 결과). 표본 시간 기본값은 Simscape와 같은 1 ms다.
for (kind, constructor) in (("torque_noise_source", TorqueNoiseSource), ("force_noise_source", ForceNoiseSource),
        ("rotational_velocity_noise_source", RotationalVelocityNoiseSource),
        ("translational_velocity_noise_source", TranslationalVelocityNoiseSource))
    register_network_component!(kind,
        (; sample_time_s=1e-3, keywords...) -> constructor(; spectral_density_input=true, sample_time_s, keywords...),
        (; sample_time=:sample_time_s, user_seed=:seed))
end
