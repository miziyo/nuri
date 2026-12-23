# 작업 501–504 (Codex 검토 지적): 유체 이음·관·펌프·탱크·작동기 부품을 케이스 파일 (CLI) 부품 type으로 등록한다.
# 케이스 키는 Julia 생성자의 키워드 이름과 같다 (대부분 Simscape 원본이 보호되어 내부 이름을 확인할 수 없다).
# 값은 SI 단위다. 문자열 값을 받는 선택 키워드는 Symbol로 바꾼다. 숫자 배열은 Vector{Float64}로,
# 같은 길이 행의 배열 (2-D 표)은 행렬 (행 = 첫 번째 축)로 바꿔 넘긴다.
# 습공기 매개변수 묶음 (moist_air), 2상 부품, 밸브 작업 폴더 부품은 여기서 등록하지 않는다.

"""
    fluid_case_value(value)

케이스 파일 값을 생성자 키워드 값으로 바꾼다. 숫자 배열은 Vector{Float64}, 행의 배열은 Matrix{Float64}다.
"""
function fluid_case_value(value)
    if isa(value, AbstractVector)
        if isempty(value)
            return Float64[]
        end
        if all(item -> isa(item, AbstractVector), value)
            column_count = length(first(value))
            if any(row -> length(row) != column_count, value)
                throw(ArgumentError("table rows must have equal lengths"))
            end
            matrix = Matrix{Float64}(undef, length(value), column_count)
            for (i, row) in enumerate(value)
                for (column, item) in enumerate(row)
                    matrix[i, column] = fluid_case_number(item)
                end
            end
            return matrix
        end
        return Float64[fluid_case_number(item) for item in value]
    end
    return value
end

function fluid_case_number(item)
    if isa(item, Real)
        return Float64(item)
    end
    throw(ArgumentError("table entries must be real numbers"))
end

"""
    fluid_case_constructor(constructor)

케이스 값을 `fluid_case_value`로 바꾼 뒤 `constructor`를 키워드로 부르는 함수를 만든다.
"""
function fluid_case_constructor(constructor)
    function case_constructor(; keywords...)
        values = Pair{Symbol, Any}[key => fluid_case_value(value) for (key, value) in pairs(keywords)]
        return constructor(; values...)
    end
    return case_constructor
end

register_network_component!("local_resistance_il", fluid_case_constructor(LocalResistanceIL), identity_case_mapping((
        :loss_spec, :forward_loss_coefficient, :reverse_loss_coefficient, :reynolds_table, :loss_table, :area_m2,
        :critical_reynolds));
    symbol_keywords=(:loss_spec,))
register_network_component!("local_resistance_tl", fluid_case_constructor(LocalResistanceTL), identity_case_mapping((
        :loss_spec, :forward_loss_coefficient, :reverse_loss_coefficient, :reynolds_table, :loss_table, :area_m2,
        :critical_reynolds));
    symbol_keywords=(:loss_spec,))
register_network_component!("local_resistance_ma", fluid_case_constructor(LocalResistanceMA), identity_case_mapping((
        :loss_spec, :forward_loss_coefficient, :reverse_loss_coefficient, :reynolds_table, :loss_table, :area_m2,
        :laminar_pressure_ratio));
    symbol_keywords=(:loss_spec,))
register_network_component!("elbow_il", fluid_case_constructor(ElbowIL), identity_case_mapping((
        :elbow_type, :diameter_m, :angle_deg, :critical_reynolds));
    symbol_keywords=(:elbow_type,))
register_network_component!("elbow_tl", fluid_case_constructor(ElbowTL), identity_case_mapping((
        :elbow_type, :diameter_m, :angle_deg, :critical_reynolds));
    symbol_keywords=(:elbow_type,))
register_network_component!("elbow_g", fluid_case_constructor(ElbowG), identity_case_mapping((
        :elbow_type, :diameter_m, :angle_deg, :laminar_pressure_ratio));
    symbol_keywords=(:elbow_type,))
register_network_component!("elbow_ma", fluid_case_constructor(ElbowMA), identity_case_mapping((
        :elbow_type, :diameter_m, :angle_deg, :laminar_pressure_ratio));
    symbol_keywords=(:elbow_type,))
register_network_component!("area_change_il", fluid_case_constructor(AreaChangeIL), identity_case_mapping((
        :loss_spec, :area_a_m2, :area_b_m2, :cone_angle_deg, :expansion_correction, :contraction_correction,
        :reynolds_table, :contraction_loss_table, :expansion_loss_table, :critical_reynolds));
    symbol_keywords=(:loss_spec,))
register_network_component!("area_change_tl", fluid_case_constructor(AreaChangeTL), identity_case_mapping((
        :loss_spec, :area_a_m2, :area_b_m2, :cone_angle_deg, :expansion_correction, :contraction_correction,
        :reynolds_table, :contraction_loss_table, :expansion_loss_table, :critical_reynolds));
    symbol_keywords=(:loss_spec,))
register_network_component!("pipe_bend_il", fluid_case_constructor(PipeBendIL), identity_case_mapping((
        :diameter_m, :bend_radius_m, :angle_deg, :elevation_gain_m, :gravity_m_s2, :roughness_m,
        :dynamic_compressibility, :initial_pressure_Pa)))
register_network_component!("pipe_bend_tl", fluid_case_constructor(PipeBendTL), identity_case_mapping((
        :diameter_m, :bend_radius_m, :angle_deg, :elevation_gain_m, :gravity_m_s2, :roughness_m,
        :dynamic_compressibility, :initial_pressure_Pa, :initial_temperature_K, :nominal_pressure_Pa,
        :nominal_temperature_K)))
register_network_component!("pipe_bend_g", fluid_case_constructor(PipeBendG), identity_case_mapping((
        :diameter_m, :bend_radius_m, :angle_deg, :roughness_m, :dynamic_compressibility, :initial_pressure_Pa,
        :initial_temperature_K, :nominal_pressure_Pa, :nominal_temperature_K)))
register_network_component!("pipe_bend_ma", fluid_case_constructor(PipeBendMA), identity_case_mapping((
        :diameter_m, :bend_radius_m, :angle_deg, :roughness_m, :initial_pressure_Pa, :initial_temperature_K,
        :humidity_spec, :initial_humidity, :saturation_humidity, :condensation_time_constant_s));
    symbol_keywords=(:humidity_spec,))
register_network_component!("fluids_pipe_il", fluid_case_constructor(FluidsPipeIL), identity_case_mapping((
        :segments, :length_m, :geometry, :diameter_m, :inner_diameter_m, :outer_diameter_m, :width_m, :height_m,
        :major_axis_m, :minor_axis_m, :side_length_m, :vertex_angle_deg, :hydraulic_diameter_m, :area_m2,
        :elevation_gain_m, :gravity_m_s2, :friction, :local_resistance, :added_length_m, :loss_coefficient,
        :roughness_m, :laminar_reynolds, :turbulent_reynolds, :shape_factor, :nominal_mass_flow_kg_s,
        :nominal_pressure_drop_Pa, :reversal_mass_flow_kg_s, :reynolds_table, :friction_factor_table,
        :dynamic_compressibility, :fluid_inertia, :initial_pressure_Pa, :initial_mass_flow_kg_s, :elevation_input,
        :gravity_input, :wall, :area_gain_m2_Pa, :gauge_pressure_table_Pa, :area_gain_table_m2, :diameter_gain_m_Pa,
        :wall_thickness_m, :youngs_modulus_Pa, :poisson_ratio, :stress_table_Pa, :strain_table,
        :wall_time_constant_s, :environment_pressure_Pa));
    symbol_keywords=(:geometry, :friction, :local_resistance, :elevation_input, :gravity_input, :wall))
register_network_component!("fluids_pipe_tl", fluid_case_constructor(FluidsPipeTL), identity_case_mapping((
        :segments, :length_m, :geometry, :diameter_m, :inner_diameter_m, :outer_diameter_m, :width_m, :height_m,
        :major_axis_m, :minor_axis_m, :side_length_m, :vertex_angle_deg, :area_m2, :hydraulic_diameter_m,
        :added_length_m, :roughness_spec, :roughness_m, :laminar_reynolds, :turbulent_reynolds, :shape_factor,
        :laminar_nusselt, :elevation_gain_m, :gravity_m_s2, :friction, :local_resistance, :loss_coefficient,
        :nominal_mass_flow_kg_s, :nominal_pressure_drop_Pa, :reversal_mass_flow_kg_s, :reynolds_table,
        :friction_factor_table, :heat_transfer, :dittus_boelter_coefficient, :dittus_boelter_reynolds_power,
        :dittus_boelter_prandtl_power, :colburn_reynolds_table, :colburn_factor_table, :nusselt_reynolds_table,
        :nusselt_prandtl_table, :nusselt_table, :heat_nominal_mass_flow_kg_s, :heat_nominal_inlet_temperature_K,
        :heat_nominal_outlet_temperature_K, :heat_nominal_wall_temperature_K, :wall, :area_gain_m2_Pa,
        :gauge_pressure_table_Pa, :area_gain_table_m2, :diameter_gain_m_Pa, :wall_thickness_m, :youngs_modulus_Pa,
        :poisson_ratio, :stress_table_Pa, :strain_table, :wall_time_constant_s, :thermal_expansion,
        :wall_expansion_1_K, :wall_reference_temperature_K, :dynamic_compressibility, :fluid_inertia,
        :initial_pressure_Pa, :initial_temperature_K, :initial_mass_flow_kg_s, :nominal_pressure_Pa,
        :nominal_temperature_K));
    symbol_keywords=(:geometry, :friction, :local_resistance, :roughness_spec, :heat_transfer, :wall))
register_network_component!("partially_filled_pipe_il", fluid_case_constructor(PartiallyFilledPipeIL),
    identity_case_mapping((
        :length_m, :area_m2, :hydraulic_diameter_m, :elevation_drop_m, :initial_level_m, :gravity_m_s2,
        :added_length_m, :roughness_m, :laminar_reynolds, :turbulent_reynolds, :shape_factor, :density_pressure_Pa)))
register_network_component!("partially_filled_pipe_tl", fluid_case_constructor(PartiallyFilledPipeTL),
    identity_case_mapping((
        :length_m, :area_m2, :hydraulic_diameter_m, :elevation_drop_m, :initial_level_m, :gravity_m_s2, :added_length_m,
        :roughness_m, :laminar_reynolds, :turbulent_reynolds, :shape_factor, :initial_temperature_K,
        :initial_pressure_Pa)))
register_network_component!("fixed_displacement_pump_il", fluid_case_constructor(FixedDisplacementPumpIL),
    identity_case_mapping((
        :displacement_m3_rad, :loss_model, :nominal_speed_rad_s, :nominal_pressure_Pa, :volumetric_efficiency,
        :mechanical_efficiency, :no_load_torque_N_m, :pressure_table_Pa, :speed_table_rad_s,
        :volumetric_efficiency_table, :mechanical_efficiency_table, :volumetric_loss_table_m3_s,
        :mechanical_loss_table_N_m, :volumetric_efficiency_limits, :mechanical_efficiency_limits,
        :pressure_threshold_Pa, :speed_threshold_rad_s));
    symbol_keywords=(:loss_model,))
register_network_component!("fixed_displacement_motor_il", fluid_case_constructor(FixedDisplacementMotorIL),
    identity_case_mapping((
        :displacement_m3_rad, :loss_model, :nominal_speed_rad_s, :nominal_pressure_Pa, :volumetric_efficiency,
        :mechanical_efficiency, :no_load_torque_N_m, :pressure_table_Pa, :speed_table_rad_s,
        :volumetric_efficiency_table, :mechanical_efficiency_table, :volumetric_loss_table_m3_s,
        :mechanical_loss_table_N_m, :volumetric_efficiency_limits, :mechanical_efficiency_limits,
        :pressure_threshold_Pa, :speed_threshold_rad_s));
    symbol_keywords=(:loss_model,))
register_network_component!("variable_displacement_pump_il", fluid_case_constructor(VariableDisplacementPumpIL),
    identity_case_mapping((
        :nominal_displacement_m3_rad, :displacement_threshold_m3_rad, :loss_model, :nominal_speed_rad_s,
        :nominal_pressure_Pa, :volumetric_efficiency, :mechanical_efficiency, :no_load_torque_N_m,
        :pressure_table_Pa, :speed_table_rad_s, :displacement_table_m3_rad, :volumetric_efficiency_table,
        :mechanical_efficiency_table, :volumetric_loss_table_m3_s, :mechanical_loss_table_N_m,
        :volumetric_efficiency_limits, :mechanical_efficiency_limits, :pressure_threshold_Pa, :speed_threshold_rad_s));
    symbol_keywords=(:loss_model,))
register_network_component!("variable_displacement_motor_il", fluid_case_constructor(VariableDisplacementMotorIL),
    identity_case_mapping((
        :nominal_displacement_m3_rad, :displacement_threshold_m3_rad, :loss_model, :nominal_speed_rad_s,
        :nominal_pressure_Pa, :volumetric_efficiency, :mechanical_efficiency, :no_load_torque_N_m,
        :pressure_table_Pa, :speed_table_rad_s, :displacement_table_m3_rad, :volumetric_efficiency_table,
        :mechanical_efficiency_table, :volumetric_loss_table_m3_s, :mechanical_loss_table_N_m,
        :volumetric_efficiency_limits, :mechanical_efficiency_limits, :pressure_threshold_Pa, :speed_threshold_rad_s));
    symbol_keywords=(:loss_model,))
register_network_component!("fixed_displacement_pump_tl", fluid_case_constructor(FixedDisplacementPumpTL),
    identity_case_mapping((
        :nominal_viscosity_Pa_s, :area_m2, :displacement_m3_rad, :loss_model, :nominal_speed_rad_s,
        :nominal_pressure_Pa, :volumetric_efficiency, :mechanical_efficiency, :no_load_torque_N_m,
        :pressure_table_Pa, :speed_table_rad_s, :volumetric_efficiency_table, :mechanical_efficiency_table,
        :volumetric_loss_table_m3_s, :mechanical_loss_table_N_m, :volumetric_efficiency_limits,
        :mechanical_efficiency_limits, :pressure_threshold_Pa, :speed_threshold_rad_s));
    symbol_keywords=(:loss_model,))
register_network_component!("fixed_displacement_motor_tl", fluid_case_constructor(FixedDisplacementMotorTL),
    identity_case_mapping((
        :nominal_viscosity_Pa_s, :area_m2, :displacement_m3_rad, :loss_model, :nominal_speed_rad_s,
        :nominal_pressure_Pa, :volumetric_efficiency, :mechanical_efficiency, :no_load_torque_N_m,
        :pressure_table_Pa, :speed_table_rad_s, :volumetric_efficiency_table, :mechanical_efficiency_table,
        :volumetric_loss_table_m3_s, :mechanical_loss_table_N_m, :volumetric_efficiency_limits,
        :mechanical_efficiency_limits, :pressure_threshold_Pa, :speed_threshold_rad_s));
    symbol_keywords=(:loss_model,))
register_network_component!("variable_displacement_pump_tl", fluid_case_constructor(VariableDisplacementPumpTL),
    identity_case_mapping((
        :nominal_viscosity_Pa_s, :area_m2, :nominal_displacement_m3_rad, :displacement_threshold_m3_rad, :loss_model,
        :nominal_speed_rad_s, :nominal_pressure_Pa, :volumetric_efficiency, :mechanical_efficiency,
        :no_load_torque_N_m, :pressure_table_Pa, :speed_table_rad_s, :displacement_table_m3_rad,
        :volumetric_efficiency_table, :mechanical_efficiency_table, :volumetric_loss_table_m3_s,
        :mechanical_loss_table_N_m, :volumetric_efficiency_limits, :mechanical_efficiency_limits,
        :pressure_threshold_Pa, :speed_threshold_rad_s));
    symbol_keywords=(:loss_model,))
register_network_component!("variable_displacement_motor_tl", fluid_case_constructor(VariableDisplacementMotorTL),
    identity_case_mapping((
        :nominal_viscosity_Pa_s, :area_m2, :nominal_displacement_m3_rad, :displacement_threshold_m3_rad, :loss_model,
        :nominal_speed_rad_s, :nominal_pressure_Pa, :volumetric_efficiency, :mechanical_efficiency,
        :no_load_torque_N_m, :pressure_table_Pa, :speed_table_rad_s, :displacement_table_m3_rad,
        :volumetric_efficiency_table, :mechanical_efficiency_table, :volumetric_loss_table_m3_s,
        :mechanical_loss_table_N_m, :volumetric_efficiency_limits, :mechanical_efficiency_limits,
        :pressure_threshold_Pa, :speed_threshold_rad_s));
    symbol_keywords=(:loss_model,))
register_network_component!("centrifugal_pump_il", fluid_case_constructor(CentrifugalPumpIL), identity_case_mapping((
        :parameterization, :nominal_flow_m3_s, :nominal_head_m, :nominal_power_W, :shutoff_head_m,
        :maximum_flow_m3_s, :reference_speed_rad_s, :threshold_fraction, :reference_density_kg_m3, :flows_m3_s,
        :heads_m, :powers_W, :speeds_rad_s, :diameter_ratio, :orientation));
    symbol_keywords=(:parameterization, :orientation))
register_network_component!("centrifugal_pump_tl", fluid_case_constructor(CentrifugalPumpTL), identity_case_mapping((
        :area_m2, :parameterization, :nominal_flow_m3_s, :nominal_head_m, :nominal_power_W, :shutoff_head_m,
        :maximum_flow_m3_s, :reference_speed_rad_s, :threshold_fraction, :reference_density_kg_m3, :flows_m3_s,
        :heads_m, :powers_W, :speeds_rad_s, :diameter_ratio, :orientation));
    symbol_keywords=(:parameterization, :orientation))
register_network_component!("jet_pump_il", fluid_case_constructor(JetPumpIL), identity_case_mapping((
        :nozzle_area_m2, :nozzle_throat_ratio, :diffuser_ratio, :nozzle_loss, :suction_loss, :throat_loss,
        :diffuser_loss, :minimum_nozzle_pressure_Pa)))
register_network_component!("jet_pump_tl", fluid_case_constructor(JetPumpTL), identity_case_mapping((
        :nozzle_area_m2, :nozzle_throat_ratio, :diffuser_ratio, :nozzle_loss, :suction_loss, :throat_loss,
        :diffuser_loss, :minimum_nozzle_pressure_Pa)))
register_network_component!("pressure_compensated_pump_il", fluid_case_constructor(PressureCompensatedPumpIL),
    identity_case_mapping((
        :maximum_displacement_m3_rad, :minimum_displacement_m3_rad, :set_pressure_Pa, :pressure_range_Pa,
        :smoothing_factor, :loss_model, :nominal_displacement_m3_rad, :nominal_speed_rad_s, :nominal_pressure_Pa,
        :volumetric_efficiency, :mechanical_efficiency, :no_load_torque_N_m, :pressure_table_Pa, :speed_table_rad_s,
        :displacement_table_m3_rad, :volumetric_efficiency_table, :mechanical_efficiency_table,
        :volumetric_loss_table_m3_s, :mechanical_loss_table_N_m, :volumetric_efficiency_limits,
        :mechanical_efficiency_limits, :pressure_threshold_Pa, :speed_threshold_rad_s));
    symbol_keywords=(:loss_model,))
register_network_component!("swash_plate", fluid_case_constructor(SwashPlate), identity_case_mapping((
        :actuator_arm_m, :pitch_radius_m, :offset_m, :viscous_friction_N_s_m, :initial_rotor_angle_rad,
        :initial_actuator_displacement_m)))
register_network_component!("valve_plate_orifice_il", fluid_case_constructor(ValvePlateOrificeIL),
    identity_case_mapping((
        :piston_pitch_radius_m, :orifice_diameter_m, :pressure_angle_rad, :phase_angle_rad, :leakage_area_m2,
        :discharge_coefficient, :critical_reynolds, :smoothing_factor)))
register_network_component!("gas_charged_accumulator_il", fluid_case_constructor(GasChargedAccumulatorIL),
    identity_case_mapping((
        :capacity_m3, :dead_volume_m3, :precharge_pressure_Pa, :specific_heat_ratio, :stiffness_Pa_m3,
        :dynamic_compressibility, :initial_liquid_volume_m3, :initial_pressure_Pa)))
register_network_component!("spring_loaded_accumulator_il", fluid_case_constructor(SpringLoadedAccumulatorIL),
    identity_case_mapping((
        :capacity_m3, :preload_pressure_Pa, :full_pressure_Pa, :stiffness_Pa_m3, :dynamic_compressibility,
        :initial_liquid_volume_m3, :initial_pressure_Pa)))
register_network_component!("tank_il", fluid_case_constructor(TankIL), identity_case_mapping((
        :inlet_heights_m, :inlet_areas_m2, :pressure_spec, :tank_pressure_Pa, :volume_spec, :tank_area_m2,
        :level_table_m, :volume_table_m3, :gravity_m_s2, :initial_volume_m3, :initial_pressure_Pa));
    symbol_keywords=(:pressure_spec, :volume_spec))
register_network_component!("gas_charged_accumulator_tl", fluid_case_constructor(GasChargedAccumulatorTL),
    identity_case_mapping((
        :capacity_m3, :dead_volume_m3, :precharge_gauge_Pa, :specific_heat_ratio, :area_m2, :stiffness_Pa_m3,
        :damping_Pa_s_m6, :initial_liquid_volume_m3, :initial_pressure_Pa, :initial_temperature_K)))
register_network_component!("tank_tl", fluid_case_constructor(TankTL), identity_case_mapping((
        :initial_temperature_K, :inlet_heights_m, :inlet_areas_m2, :pressure_spec, :tank_pressure_Pa, :volume_spec,
        :tank_area_m2, :level_table_m, :volume_table_m3, :gravity_m_s2, :initial_volume_m3, :initial_pressure_Pa));
    symbol_keywords=(:pressure_spec, :volume_spec))
register_network_component!("tank_g_il", fluid_case_constructor(TankGIL), identity_case_mapping((
        :total_volume_m3, :gas_inlet_areas_m2, :initial_pressure_Pa, :initial_temperature_K, :inlet_heights_m,
        :inlet_areas_m2, :pressure_spec, :tank_pressure_Pa, :volume_spec, :tank_area_m2, :level_table_m,
        :volume_table_m3, :gravity_m_s2, :initial_volume_m3));
    symbol_keywords=(:pressure_spec, :volume_spec))
register_network_component!("tank_g_tl", fluid_case_constructor(TankGTL), identity_case_mapping((
        :initial_liquid_temperature_K, :total_volume_m3, :gas_inlet_areas_m2, :initial_pressure_Pa,
        :initial_temperature_K, :inlet_heights_m, :inlet_areas_m2, :pressure_spec, :tank_pressure_Pa, :volume_spec,
        :tank_area_m2, :level_table_m, :volume_table_m3, :gravity_m_s2, :initial_volume_m3));
    symbol_keywords=(:pressure_spec, :volume_spec))
register_network_component!("single_acting_actuator_il", fluid_case_constructor(SingleActingActuatorIL),
    identity_case_mapping((
        :piston_area_m2, :stroke_m, :dead_volume_m3, :orientation, :environment_spec, :environment_pressure_Pa,
        :hard_stop_model, :stiffness_N_m, :damping_N_s_m, :transition_m, :restitution, :velocity_tolerance_m_s,
        :force_tolerance_N, :initial_displacement_m, :dynamic_compressibility, :initial_pressure_Pa,
        :nominal_pressure_Pa));
    symbol_keywords=(:orientation, :environment_spec, :hard_stop_model))
register_network_component!("double_acting_actuator_il", fluid_case_constructor(DoubleActingActuatorIL),
    identity_case_mapping((
        :piston_area_A_m2, :piston_area_B_m2, :stroke_m, :dead_volume_A_m3, :dead_volume_B_m3, :orientation,
        :environment_spec, :environment_pressure_Pa, :hard_stop_model, :stiffness_N_m, :damping_N_s_m, :transition_m,
        :restitution, :velocity_tolerance_m_s, :force_tolerance_N, :initial_displacement_m, :dynamic_compressibility,
        :initial_pressure_A_Pa, :initial_pressure_B_Pa, :nominal_pressure_A_Pa, :nominal_pressure_B_Pa));
    symbol_keywords=(:orientation, :environment_spec, :hard_stop_model))
register_network_component!("single_acting_rotary_actuator_il", fluid_case_constructor(SingleActingRotaryActuatorIL),
    identity_case_mapping((
        :volume_displacement_m3_rad, :stroke_rad, :dead_volume_m3, :orientation, :environment_spec,
        :environment_pressure_Pa, :hard_stop_model, :stiffness_N_m_rad, :damping_N_m_s_rad, :transition_rad,
        :restitution, :velocity_tolerance_rad_s, :torque_tolerance_N_m, :initial_angle_rad, :dynamic_compressibility,
        :initial_pressure_Pa, :nominal_pressure_Pa));
    symbol_keywords=(:orientation, :environment_spec, :hard_stop_model))
register_network_component!("double_acting_rotary_actuator_il", fluid_case_constructor(DoubleActingRotaryActuatorIL),
    identity_case_mapping((
        :volume_displacement_A_m3_rad, :volume_displacement_B_m3_rad, :stroke_rad, :dead_volume_A_m3,
        :dead_volume_B_m3, :orientation, :environment_spec, :environment_pressure_Pa, :hard_stop_model,
        :stiffness_N_m_rad, :damping_N_m_s_rad, :transition_rad, :restitution, :velocity_tolerance_rad_s,
        :torque_tolerance_N_m, :initial_angle_rad, :dynamic_compressibility, :initial_pressure_A_Pa,
        :initial_pressure_B_Pa, :nominal_pressure_A_Pa, :nominal_pressure_B_Pa));
    symbol_keywords=(:orientation, :environment_spec, :hard_stop_model))
register_network_component!("single_acting_actuator_tl", fluid_case_constructor(SingleActingActuatorTL),
    identity_case_mapping((
        :piston_area_m2, :stroke_m, :dead_volume_m3, :orientation, :environment_spec, :environment_pressure_Pa,
        :hard_stop_model, :stiffness_N_m, :damping_N_s_m, :transition_m, :restitution, :velocity_tolerance_m_s,
        :force_tolerance_N, :initial_displacement_m, :initial_pressure_Pa, :initial_temperature_K));
    symbol_keywords=(:orientation, :environment_spec, :hard_stop_model))
register_network_component!("double_acting_actuator_tl", fluid_case_constructor(DoubleActingActuatorTL),
    identity_case_mapping((
        :piston_area_A_m2, :piston_area_B_m2, :stroke_m, :dead_volume_A_m3, :dead_volume_B_m3, :orientation,
        :environment_spec, :environment_pressure_Pa, :hard_stop_model, :stiffness_N_m, :damping_N_s_m, :transition_m,
        :restitution, :velocity_tolerance_m_s, :force_tolerance_N, :initial_displacement_m, :initial_pressure_A_Pa,
        :initial_pressure_B_Pa, :initial_temperature_A_K, :initial_temperature_B_K));
    symbol_keywords=(:orientation, :environment_spec, :hard_stop_model))
register_network_component!("single_acting_actuator_g", fluid_case_constructor(SingleActingActuatorG),
    identity_case_mapping((
        :piston_area_m2, :area_A_m2, :stroke_m, :dead_volume_m3, :orientation, :environment_spec,
        :environment_pressure_Pa, :hard_stop_model, :stiffness_N_m, :damping_N_s_m, :transition_m, :restitution,
        :velocity_tolerance_m_s, :force_tolerance_N, :initial_displacement_m, :initial_pressure_Pa,
        :initial_temperature_K));
    symbol_keywords=(:orientation, :environment_spec, :hard_stop_model))
register_network_component!("double_acting_actuator_g", fluid_case_constructor(DoubleActingActuatorG),
    identity_case_mapping((
        :piston_area_A_m2, :piston_area_B_m2, :area_A_m2, :area_B_m2, :stroke_m, :dead_volume_A_m3,
        :dead_volume_B_m3, :orientation, :environment_spec, :environment_pressure_Pa, :hard_stop_model,
        :stiffness_N_m, :damping_N_s_m, :transition_m, :restitution, :velocity_tolerance_m_s, :force_tolerance_N,
        :initial_displacement_m, :initial_pressure_A_Pa, :initial_pressure_B_Pa, :initial_temperature_A_K,
        :initial_temperature_B_K));
    symbol_keywords=(:orientation, :environment_spec, :hard_stop_model))
register_network_component!("single_acting_actuator_ma", fluid_case_constructor(SingleActingActuatorMA),
    identity_case_mapping((
        :piston_area_m2, :area_A_m2, :stroke_m, :dead_volume_m3, :orientation, :environment_spec,
        :environment_pressure_Pa, :hard_stop_model, :stiffness_N_m, :damping_N_s_m, :transition_m, :restitution,
        :velocity_tolerance_m_s, :force_tolerance_N, :initial_displacement_m, :initial_pressure_Pa,
        :initial_temperature_K));
    symbol_keywords=(:orientation, :environment_spec, :hard_stop_model))
register_network_component!("double_acting_actuator_ma", fluid_case_constructor(DoubleActingActuatorMA),
    identity_case_mapping((
        :piston_area_A_m2, :piston_area_B_m2, :area_A_m2, :area_B_m2, :stroke_m, :dead_volume_A_m3,
        :dead_volume_B_m3, :orientation, :environment_spec, :environment_pressure_Pa, :hard_stop_model,
        :stiffness_N_m, :damping_N_s_m, :transition_m, :restitution, :velocity_tolerance_m_s, :force_tolerance_N,
        :initial_displacement_m, :initial_pressure_A_Pa, :initial_pressure_B_Pa, :initial_temperature_A_K,
        :initial_temperature_B_K));
    symbol_keywords=(:orientation, :environment_spec, :hard_stop_model))
register_network_component!("double_acting_actuator_g_il", fluid_case_constructor(DoubleActingActuatorGIL),
    identity_case_mapping((
        :piston_area_A_m2, :piston_area_B_m2, :area_B_m2, :stroke_m, :dead_volume_A_m3, :dead_volume_B_m3,
        :orientation, :environment_spec_A, :environment_pressure_A_Pa, :environment_spec_B,
        :environment_pressure_B_Pa, :hard_stop_model, :stiffness_N_m, :damping_N_s_m, :transition_m, :restitution,
        :velocity_tolerance_m_s, :force_tolerance_N, :initial_displacement_m, :dynamic_compressibility,
        :initial_pressure_A_Pa, :nominal_pressure_A_Pa, :initial_pressure_B_Pa, :initial_temperature_B_K));
    symbol_keywords=(:orientation, :environment_spec_A, :environment_spec_B, :hard_stop_model))
register_network_component!("double_acting_actuator_tl_g", fluid_case_constructor(DoubleActingActuatorTLG),
    identity_case_mapping((
        :piston_area_A_m2, :piston_area_B_m2, :area_B_m2, :stroke_m, :dead_volume_A_m3, :dead_volume_B_m3,
        :orientation, :environment_spec_A, :environment_pressure_A_Pa, :environment_spec_B,
        :environment_pressure_B_Pa, :hard_stop_model, :stiffness_N_m, :damping_N_s_m, :transition_m, :restitution,
        :velocity_tolerance_m_s, :force_tolerance_N, :initial_displacement_m, :initial_pressure_A_Pa,
        :initial_temperature_A_K, :initial_pressure_B_Pa, :initial_temperature_B_K));
    symbol_keywords=(:orientation, :environment_spec_A, :environment_spec_B, :hard_stop_model))
register_network_component!("rotating_channel_il", fluid_case_constructor(RotatingChannelIL), identity_case_mapping((
        :channel_area_m2, :radius_B_m, :discharge_coefficient, :critical_reynolds)))
register_network_component!("rotating_cylinder_force_il", fluid_case_constructor(RotatingCylinderForceIL),
    identity_case_mapping((
        :outer_radius_m, :inner_radius_m, :fluid_radius_m, :orientation));
    symbol_keywords=(:orientation,))
register_network_component!("rotating_single_acting_actuator_il",
    fluid_case_constructor(RotatingSingleActingActuatorIL), identity_case_mapping((
        :outer_radius_m, :inner_radius_m, :fluid_radius_m, :channel_area_m2, :discharge_coefficient,
        :critical_reynolds, :orientation, :stroke_m, :dead_volume_m3, :environment_spec, :environment_pressure_Pa,
        :hard_stop_model, :stiffness_N_m, :damping_N_s_m, :transition_m, :restitution, :velocity_tolerance_m_s,
        :force_tolerance_N, :initial_displacement_m, :dynamic_compressibility, :initial_pressure_Pa,
        :nominal_pressure_Pa));
    symbol_keywords=(:orientation, :environment_spec, :hard_stop_model))
register_network_component!("single_acting_actuator_il_pb", fluid_case_constructor(SingleActingActuatorILPB),
    identity_case_mapping((
        :piston_side, :orientation, :piston_area_m2, :stroke_m, :rod_length_m, :dead_volume_m3, :environment_spec,
        :environment_pressure_Pa, :hard_stop_model, :stiffness_N_m, :damping_N_s_m, :transition_m,
        :dynamic_compressibility, :initial_pressure_Pa, :nominal_pressure_Pa, :initial_length_m));
    symbol_keywords=(:piston_side, :orientation, :environment_spec, :hard_stop_model))
register_network_component!("double_acting_actuator_il_pb", fluid_case_constructor(DoubleActingActuatorILPB),
    identity_case_mapping((
        :piston_side, :piston_area_A_m2, :piston_area_B_m2, :stroke_m, :rod_length_m, :dead_volume_A_m3,
        :dead_volume_B_m3, :environment_spec, :environment_pressure_Pa, :hard_stop_model, :stiffness_N_m,
        :damping_N_s_m, :transition_m, :dynamic_compressibility, :initial_pressure_A_Pa, :initial_pressure_B_Pa,
        :nominal_pressure_A_Pa, :nominal_pressure_B_Pa, :initial_length_m));
    symbol_keywords=(:piston_side, :environment_spec, :hard_stop_model))
register_network_component!("cylinder_friction_il", fluid_case_constructor(CylinderFrictionIL), identity_case_mapping((
        :breakaway_ratio, :breakaway_velocity_m_s, :preload_N, :coulomb_coefficient_N_Pa, :viscous_N_s_m,
        :environment_spec, :environment_pressure_Pa));
    symbol_keywords=(:environment_spec,))
register_network_component!("cylinder_friction_tl", fluid_case_constructor(CylinderFrictionTL), identity_case_mapping((
        :breakaway_ratio, :breakaway_velocity_m_s, :preload_N, :coulomb_coefficient_N_Pa, :viscous_N_s_m,
        :environment_spec, :environment_pressure_Pa));
    symbol_keywords=(:environment_spec,))
register_network_component!("cylinder_friction_il_pb", fluid_case_constructor(CylinderFrictionILPB),
    identity_case_mapping((
        :breakaway_ratio, :breakaway_velocity_m_s, :preload_N, :coulomb_coefficient_N_Pa, :viscous_N_s_m,
        :environment_spec, :environment_pressure_Pa));
    symbol_keywords=(:environment_spec,))
register_network_component!("cylinder_cushion_il", fluid_case_constructor(CylinderCushionIL), identity_case_mapping((
        :plunger_area_m2, :plunger_length_m, :initial_position_m, :orientation, :cushion_orifice_area_m2,
        :plunger_leakage_area_m2, :cracking_pressure_Pa, :maximum_pressure_Pa, :check_valve_maximum_area_m2,
        :check_valve_leakage_area_m2, :smoothing_factor));
    symbol_keywords=(:orientation,))
register_network_component!("cylinder_cushion_il_pb", fluid_case_constructor(CylinderCushionILPB),
    identity_case_mapping((
        :plunger_area_m2, :plunger_length_m, :cushion_orifice_area_m2, :plunger_leakage_area_m2,
        :cracking_pressure_Pa, :maximum_pressure_Pa, :check_valve_maximum_area_m2, :check_valve_leakage_area_m2,
        :smoothing_factor)))
register_network_component!("cylinder_cushion_tl", fluid_case_constructor(CylinderCushionTL), identity_case_mapping((
        :piston_area_m2, :plunger_area_m2, :plunger_length_m, :initial_position_m, :orientation,
        :cushion_orifice_area_m2, :plunger_leakage_area_m2, :cracking_pressure_Pa, :maximum_pressure_Pa,
        :check_valve_maximum_area_m2, :check_valve_leakage_area_m2, :smoothing_factor));
    symbol_keywords=(:orientation,))
register_network_component!("air_muscle_actuator_g", fluid_case_constructor(AirMuscleActuatorG), identity_case_mapping((
        :braid_length_m, :turn_count, :thickness_m, :initial_length_m, :area_A_m2, :environment_spec,
        :environment_pressure_Pa, :stop_stiffness_N_m, :stop_damping_N_s_m, :initial_pressure_Pa,
        :initial_temperature_K));
    symbol_keywords=(:environment_spec,))

# 작업 509 접합부 (T, Y; IL, TL, MA).
const T_JUNCTION_CASE_KEYS = (:area_main_m2, :area_branch_m2, :loss_model, :main_converging_loss,
    :main_diverging_loss, :branch_converging_loss, :branch_diverging_loss, :loss_coefficient_a, :loss_coefficient_b,
    :loss_coefficient_c, :critical_reynolds, :zero_flow_reynolds, :time_constant_s, :initial_configuration)
const Y_JUNCTION_CASE_KEYS = (:area_main_m2, :area_branch_m2, :angle_deg, :loss_model, :main_converging_loss,
    :main_diverging_loss, :branch_converging_loss, :branch_diverging_loss, :saturation_ratio, :smoothing_factor,
    :critical_reynolds, :zero_flow_reynolds, :time_constant_s, :initial_configuration)
const CROSS_JUNCTION_CASE_KEYS = (:area_main_m2, :area_side_m2, :loss_model, :saturation_ratio, :smoothing_factor,
    :enable_diverging, :enable_converging, :enable_perpendicular, :enable_colliding, :diverging_straight_loss, :diverging_turning_loss,
    :converging_straight_loss, :converging_turning_loss, :perpendicular_straight_loss, :perpendicular_turning_in_loss,
    :perpendicular_turning_out_loss, :colliding_straight_loss, :colliding_turning_loss, :critical_reynolds,
    :zero_flow_reynolds, :time_constant_s, :initial_configuration)
const JUNCTION_MA_CASE_KEYS = (:laminar_pressure_ratio, :zero_flow_pressure_ratio)
for (kind, constructor, keys) in (("t_junction_il", TJunctionIL, T_JUNCTION_CASE_KEYS),
        ("t_junction_tl", TJunctionTL, T_JUNCTION_CASE_KEYS),
        ("t_junction_ma", TJunctionMA, (T_JUNCTION_CASE_KEYS..., JUNCTION_MA_CASE_KEYS...)),
        ("y_junction_il", YJunctionIL, Y_JUNCTION_CASE_KEYS), ("y_junction_tl", YJunctionTL, Y_JUNCTION_CASE_KEYS),
        ("y_junction_ma", YJunctionMA, (Y_JUNCTION_CASE_KEYS..., JUNCTION_MA_CASE_KEYS...)),
        ("cross_junction_il", CrossJunctionIL, CROSS_JUNCTION_CASE_KEYS),
        ("cross_junction_tl", CrossJunctionTL, CROSS_JUNCTION_CASE_KEYS),
        ("cross_junction_ma", CrossJunctionMA, (CROSS_JUNCTION_CASE_KEYS..., JUNCTION_MA_CASE_KEYS...)))
    register_network_component!(kind, fluid_case_constructor(constructor), identity_case_mapping(keys);
        symbol_keywords=(:loss_model, :initial_configuration))
end

# 작업 505h Hydraulics (SH) 국부 저항.
const SH_LAMINAR_CASE_KEYS = (:laminar_spec, :laminar_pressure_ratio, :critical_reynolds)
const SH_TABLE_CASE_KEYS = (:model, :reynolds_table, :loss_table, :interpolation, :extrapolation)
const SH_CASE_SYMBOLS = (:elbow_type, :laminar_spec, :model, :interpolation, :extrapolation)
register_network_component!("hydraulic_elbow", fluid_case_constructor(HydraulicElbow),
    identity_case_mapping((:elbow_type, :diameter_m, :angle_deg, SH_LAMINAR_CASE_KEYS...));
    symbol_keywords=SH_CASE_SYMBOLS)
register_network_component!("hydraulic_local_resistance", fluid_case_constructor(HydraulicLocalResistance),
    identity_case_mapping((:area_m2, :forward_loss, :reverse_loss, SH_LAMINAR_CASE_KEYS..., SH_TABLE_CASE_KEYS...));
    symbol_keywords=SH_CASE_SYMBOLS)
register_network_component!("hydraulic_gradual_area_change", fluid_case_constructor(HydraulicGradualAreaChange),
    identity_case_mapping((:small_diameter_m, :large_diameter_m, :cone_angle_deg, :correction_factor,
    SH_LAMINAR_CASE_KEYS..., SH_TABLE_CASE_KEYS...));
    symbol_keywords=SH_CASE_SYMBOLS)
register_network_component!("hydraulic_sudden_area_change", fluid_case_constructor(HydraulicSuddenAreaChange),
    identity_case_mapping((:small_diameter_m, :large_diameter_m, :correction_factor, SH_LAMINAR_CASE_KEYS...,
    SH_TABLE_CASE_KEYS...));
    symbol_keywords=SH_CASE_SYMBOLS)
register_network_component!("hydraulic_t_junction", fluid_case_constructor(HydraulicTJunction),
    identity_case_mapping((:main_diameter_m, :branch_diameter_m, SH_LAMINAR_CASE_KEYS..., :loss_ab, :loss_ba, :loss_aa1,
    :loss_a1a, :loss_a1b, :loss_ba1));
    symbol_keywords=SH_CASE_SYMBOLS)
register_network_component!("hydraulic_pipe_bend", fluid_case_constructor(HydraulicPipeBend),
    identity_case_mapping((:diameter_m, :bend_radius_m, :angle_deg, :roughness_m, :critical_reynolds, :compressibility,
    :initial_pressure_Pa));
    symbol_keywords=SH_CASE_SYMBOLS)

# 작업 504d Receiver Accumulator (2P).
register_network_component!("receiver_accumulator_2p", fluid_case_constructor(ReceiverAccumulator2P),
    identity_case_mapping((:volume_m3, :tank_area_m2, :port_areas_m2, :smoothing_fraction, :vapor_heat_coefficient,
        :liquid_heat_coefficient, :phase_change_time_s, :initial_pressure_Pa, :fraction_spec, :initial_liquid_fraction,
        :saturated_init, :energy_spec, :initial_subcooling_K, :initial_superheating_K, :initial_liquid_temperature_K,
        :initial_vapor_temperature_K, :initial_liquid_enthalpy_J_kg, :initial_vapor_enthalpy_J_kg,
        :initial_liquid_energy_J_kg, :initial_vapor_energy_J_kg));
    symbol_keywords=(:fraction_spec, :energy_spec))

# 작업 501n 3-Zone Pipe (2P).
register_network_component!("three_zone_pipe_2p", fluid_case_constructor(ThreeZonePipe2P),
    identity_case_mapping((:length_m, :area_m2, :hydraulic_diameter_m, :elevation_gain_m, :gravity_m_s2,
        :added_length_m, :roughness_m, :laminar_reynolds, :turbulent_reynolds, :shape_factor, :external_heat_coefficient,
        :wall_thickness_m, :wall_conductivity, :wall_specific_heat, :wall_density, :external_fin_ratio,
        :external_fin_efficiency, :internal_fin_ratio, :internal_fin_efficiency, :heat_coefficient_spec, :colburn_liquid,
        :colburn_mixture, :colburn_vapor, :laminar_nusselt, :energy_spec, :initial_pressure_Pa, :initial_temperature_K,
        :initial_quality, :initial_void_fraction, :initial_enthalpy_J_kg, :initial_internal_energy_J_kg,
        :initial_mass_flow_kg_s)); symbol_keywords=(:heat_coefficient_spec, :energy_spec))

# 작업 505i SH Pumps and Motors.
const SH_MACHINE_CASE_KEYS = (:loss_model, :nominal_speed_rad_s, :nominal_pressure_Pa, :nominal_viscosity_m2_s,
    :nominal_density_kg_m3, :volumetric_efficiency, :no_load_torque_N_m, :torque_pressure_coefficient, :pressure_table_Pa,
    :speed_table_rad_s, :volumetric_efficiency_table, :mechanical_efficiency_table, :volumetric_loss_table_m3_s,
    :mechanical_loss_table_N_m, :pressure_threshold_Pa, :speed_threshold_rad_s)
const SH_VARIABLE_MACHINE_CASE_KEYS = (:maximum_displacement_m3_rad, :maximum_stroke_m, :displacement_model,
    :control_table_m, :displacement_table_m3_rad, :interpolation, :extrapolation, :loss_displacement_table_m3_rad,
    :displacement_threshold_m3_rad, SH_MACHINE_CASE_KEYS...)
const SH_MACHINE_CASE_SYMBOLS = (:loss_model, :displacement_model, :interpolation, :extrapolation, :model)
register_network_component!("hydraulic_fixed_displacement_pump", fluid_case_constructor(HydraulicFixedDisplacementPump),
    identity_case_mapping((:displacement_m3_rad, SH_MACHINE_CASE_KEYS...));
    symbol_keywords=SH_MACHINE_CASE_SYMBOLS)
register_network_component!("hydraulic_fixed_displacement_motor",
    fluid_case_constructor(HydraulicFixedDisplacementMotor), identity_case_mapping((:displacement_m3_rad,
    SH_MACHINE_CASE_KEYS...));
    symbol_keywords=SH_MACHINE_CASE_SYMBOLS)
register_network_component!("hydraulic_variable_displacement_pump",
    fluid_case_constructor(HydraulicVariableDisplacementPump), identity_case_mapping(SH_VARIABLE_MACHINE_CASE_KEYS);
    symbol_keywords=SH_MACHINE_CASE_SYMBOLS)
register_network_component!("hydraulic_variable_displacement_motor",
    fluid_case_constructor(HydraulicVariableDisplacementMotor), identity_case_mapping(SH_VARIABLE_MACHINE_CASE_KEYS);
    symbol_keywords=SH_MACHINE_CASE_SYMBOLS)
register_network_component!("hydraulic_pressure_compensated_pump",
    fluid_case_constructor(HydraulicPressureCompensatedPump), identity_case_mapping((:maximum_displacement_m3_rad,
    :setting_pressure_Pa, :regulation_range_Pa, :volumetric_efficiency, :total_efficiency, :nominal_pressure_Pa,
    :nominal_speed_rad_s, :nominal_viscosity_m2_s, :nominal_density_kg_m3));
    symbol_keywords=SH_MACHINE_CASE_SYMBOLS)
register_network_component!("hydraulic_centrifugal_pump", fluid_case_constructor(HydraulicCentrifugalPump),
    identity_case_mapping((:model, :c1, :c2, :c3, :c4, :correction_factor, :design_flow_m3_s, :reference_speed_rad_s,
    :reference_density_kg_m3, :leakage_resistance_Pa_s_m3, :constant_torque_N_m, :torque_pressure_coefficient,
    :speed_threshold_rad_s, :flow_table_m3_s, :pressure_table_Pa, :power_flow_table_m3_s, :power_table_W,
    :speed_table_rad_s, :flow_2d_table_m3_s, :pressure_2d_table_Pa, :power_2d_table_W, :interpolation, :extrapolation));
    symbol_keywords=SH_MACHINE_CASE_SYMBOLS)
register_network_component!("hydraulic_jet_pump", fluid_case_constructor(HydraulicJetPump),
    identity_case_mapping((:nozzle_area_m2, :throat_area_m2, :diffuser_coefficient, :nozzle_loss, :entry_loss,
    :throat_loss, :diffuser_loss));
    symbol_keywords=SH_MACHINE_CASE_SYMBOLS)
register_network_component!("hydraulic_swash_plate", fluid_case_constructor(HydraulicSwashPlate),
    identity_case_mapping((:actuator_arm_m, :pitch_radius_m, :offset_m, :viscous_friction_N_s_m,
    :initial_rotor_angle_rad, :initial_actuator_displacement_m));
    symbol_keywords=SH_MACHINE_CASE_SYMBOLS)
register_network_component!("hydraulic_porting_plate_orifice", fluid_case_constructor(HydraulicPortingPlateOrifice),
    identity_case_mapping((:piston_pitch_radius_m, :orifice_diameter_m, :pressure_angle_rad, :phase_angle_rad,
    :slot_angle_rad, :slot_area_m2, :discharge_coefficient, :critical_reynolds, :leakage_area_m2));
    symbol_keywords=SH_MACHINE_CASE_SYMBOLS)
register_network_component!("hydraulic_angle_sensor", fluid_case_constructor(HydraulicAngleSensor),
    identity_case_mapping((:phase_angle_rad,));
    symbol_keywords=SH_MACHINE_CASE_SYMBOLS)

# 작업 505j SH 실린더, 축압기, 저장조. 실린더·회전 작동기·H-G·축압기·단순 실린더는 생성 함수다.
const SH_CYLINDER_STOP_KEYS = (:specific_heat_ratio, :hard_stop_model, :orientation)
const SH_CYLINDER_CASE_SYMBOLS = (:hard_stop_model, :orientation, :measurement, :environment_spec, :interpolation,
    :extrapolation)
register_network_component!("hydraulic_single_acting_cylinder", fluid_case_constructor(HydraulicSingleActingCylinder),
    identity_case_mapping((:area_m2, :stroke_m, :dead_volume_m3, :initial_position_m, :initial_pressure_Pa,
    :stiffness_N_m, :damping_N_s_m, :transition_m, SH_CYLINDER_STOP_KEYS...));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)
register_network_component!("hydraulic_double_acting_cylinder", fluid_case_constructor(HydraulicDoubleActingCylinder),
    identity_case_mapping((:area_A_m2, :area_B_m2, :stroke_m, :dead_volume_A_m3, :dead_volume_B_m3, :initial_position_m,
    :initial_pressure_A_Pa, :initial_pressure_B_Pa, :stiffness_N_m, :damping_N_s_m, :transition_m,
    SH_CYLINDER_STOP_KEYS...));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)
register_network_component!("hydraulic_single_acting_rotary_actuator",
    fluid_case_constructor(HydraulicSingleActingRotaryActuator), identity_case_mapping((:displacement_m3_rad,
    :stroke_rad, :dead_volume_m3, :initial_angle_rad, :leakage_coefficient_m3_s_Pa, :stiffness_N_m_rad,
    :damping_N_m_s_rad, :transition_rad, SH_CYLINDER_STOP_KEYS...));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)
register_network_component!("hydraulic_double_acting_rotary_actuator",
    fluid_case_constructor(HydraulicDoubleActingRotaryActuator), identity_case_mapping((:displacement_m3_rad,
    :stroke_rad, :dead_volume_A_m3, :dead_volume_B_m3, :initial_angle_rad, :leakage_coefficient_m3_s_Pa,
    :stiffness_N_m_rad, :damping_N_m_s_rad, :transition_rad, SH_CYLINDER_STOP_KEYS...));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)
register_network_component!("hydraulic_gas_actuator", fluid_case_constructor(HydraulicGasActuator),
    identity_case_mapping((:piston_area_A_m2, :piston_area_B_m2, :area_B_m2, :stroke_m, :initial_position_m,
    :compressibility, :dead_volume_A_m3, :initial_pressure_A_Pa, :dead_volume_B_m3, :initial_pressure_B_Pa,
    :initial_temperature_B_K, :environment_spec, :environment_pressure_Pa, :stiffness_N_m, :damping_N_s_m,
    :transition_m, :restitution, :velocity_tolerance_m_s, :force_tolerance_N, :measurement, SH_CYLINDER_STOP_KEYS...));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)
register_network_component!("hydraulic_single_acting_simple_cylinder",
    fluid_case_constructor(HydraulicSingleActingSimpleCylinder), identity_case_mapping((:area_m2, :stroke_m,
    :initial_position_m, :penetration_coefficient_N_s_m2, :orientation));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)
register_network_component!("hydraulic_double_acting_simple_cylinder",
    fluid_case_constructor(HydraulicDoubleActingSimpleCylinder), identity_case_mapping((:area_A_m2, :area_B_m2,
    :stroke_m, :initial_position_m, :penetration_coefficient_N_s_m2, :orientation));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)
register_network_component!("hydraulic_cylinder_cushion", fluid_case_constructor(HydraulicCylinderCushion),
    identity_case_mapping((:piston_area_m2, :initial_position_m, :orientation, :orifice_area_m2,
    :orifice_discharge_coefficient, :opening_table_m, :area_table_m2, :interpolation, :extrapolation,
    :variable_discharge_coefficient, :variable_leakage_area_m2, :check_area_m2, :check_cracking_pressure_Pa,
    :check_opening_pressure_Pa, :check_discharge_coefficient, :check_leakage_area_m2));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)
register_network_component!("hydraulic_cylinder_friction", fluid_case_constructor(HydraulicCylinderFriction),
    identity_case_mapping((:preload_force_N, :pressure_coefficient_N_Pa, :breakaway_ratio, :viscous_coefficient_N_s_m,
    :transition_coefficient_s_m, :velocity_threshold_m_s));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)
register_network_component!("hydraulic_rotating_cylinder_force", fluid_case_constructor(HydraulicRotatingCylinderForce),
    identity_case_mapping((:outer_radius_m, :inner_radius_m, :fluid_radius_m, :density_kg_m3, :orientation));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)
register_network_component!("hydraulic_gas_charged_accumulator", fluid_case_constructor(HydraulicGasChargedAccumulator),
    identity_case_mapping((:capacity_m3, :dead_volume_m3, :preload_pressure_Pa, :specific_heat_ratio, :stiffness_Pa_m3,
    :penetration_Pa_s_m6, :initial_volume_m3));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)
register_network_component!("hydraulic_spring_loaded_accumulator",
    fluid_case_constructor(HydraulicSpringLoadedAccumulator), identity_case_mapping((:capacity_m3, :preload_pressure_Pa,
    :maximum_pressure_Pa, :stiffness_Pa_m3, :penetration_Pa_s_m6, :initial_volume_m3));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)
register_network_component!("hydraulic_reservoir", fluid_case_constructor(HydraulicReservoir),
    identity_case_mapping((:pressure_Pa, :initial_volume_m3, :return_diameter_m, :loss_coefficient));
    symbol_keywords=SH_CYLINDER_CASE_SYMBOLS)

# 작업 505k SH 저압 블록, 관로, Hydraulic Fluid. 관 7종과 탱크 2종은 생성 함수다.
const SH_PIPE_TUBE_KEYS = (:cross_section, :diameter_m, :area_m2, :hydraulic_diameter_m, :shape_factor, :length_m,
    :added_length_m, :roughness_m, :laminar_reynolds, :turbulent_reynolds)
const SH_PIPE_WALL_KEYS = (:wall_type, :pressure_diameter_coefficient_m_Pa, :time_constant_s, :specific_heat_ratio)
const SH_SEGMENTED_PIPE_KEYS = (:segments, :diameter_m, :length_m, :added_length_m, :roughness_m, :laminar_reynolds,
    :turbulent_reynolds, SH_PIPE_WALL_KEYS..., :initial_pressure_Pa, :initial_flow_rate_m3_s)
const SH_LOW_PRESSURE_CASE_SYMBOLS = (:cross_section, :wall_type, :level_spec, :interpolation, :extrapolation)
register_network_component!("hydraulic_resistive_pipe_lp", fluid_case_constructor(HydraulicResistivePipeLP),
    identity_case_mapping((SH_PIPE_TUBE_KEYS..., :elevation_A_m, :elevation_B_m, :gravity_m_s2));
    symbol_keywords=SH_LOW_PRESSURE_CASE_SYMBOLS)
register_network_component!("hydraulic_resistive_pipe_lp_variable_elevation",
    fluid_case_constructor(HydraulicResistivePipeLPVariableElevation), identity_case_mapping((SH_PIPE_TUBE_KEYS...,
    :gravity_m_s2));
    symbol_keywords=SH_LOW_PRESSURE_CASE_SYMBOLS)
register_network_component!("hydraulic_pipe_lp", fluid_case_constructor(HydraulicPipeLP),
    identity_case_mapping((SH_PIPE_TUBE_KEYS..., SH_PIPE_WALL_KEYS..., :elevation_A_m, :elevation_B_m, :gravity_m_s2,
    :initial_pressure_Pa));
    symbol_keywords=SH_LOW_PRESSURE_CASE_SYMBOLS)
register_network_component!("hydraulic_pipe_lp_variable_elevation",
    fluid_case_constructor(HydraulicPipeLPVariableElevation), identity_case_mapping((SH_PIPE_TUBE_KEYS...,
    SH_PIPE_WALL_KEYS..., :gravity_m_s2, :initial_pressure_Pa));
    symbol_keywords=SH_LOW_PRESSURE_CASE_SYMBOLS)
register_network_component!("hydraulic_pipeline", fluid_case_constructor(HydraulicPipeline),
    identity_case_mapping((SH_PIPE_TUBE_KEYS..., SH_PIPE_WALL_KEYS..., :initial_pressure_Pa));
    symbol_keywords=SH_LOW_PRESSURE_CASE_SYMBOLS)
register_network_component!("hydraulic_segmented_pipe_lp", fluid_case_constructor(HydraulicSegmentedPipeLP),
    identity_case_mapping((SH_SEGMENTED_PIPE_KEYS..., :elevation_A_m, :elevation_B_m, :gravity_m_s2));
    symbol_keywords=SH_LOW_PRESSURE_CASE_SYMBOLS)
register_network_component!("hydraulic_segmented_pipeline", fluid_case_constructor(HydraulicSegmentedPipeline),
    identity_case_mapping(SH_SEGMENTED_PIPE_KEYS);
    symbol_keywords=SH_LOW_PRESSURE_CASE_SYMBOLS)
register_network_component!("hydraulic_rotating_pipe", fluid_case_constructor(HydraulicRotatingPipe),
    identity_case_mapping((:area_m2, :radius_m, :discharge_coefficient));
    symbol_keywords=SH_LOW_PRESSURE_CASE_SYMBOLS)
register_network_component!("hydraulic_constant_head_tank", fluid_case_constructor(HydraulicConstantHeadTank),
    identity_case_mapping((:pressure_Pa, :fluid_level_m, :pipe_diameter_m, :loss_coefficient, :gravity_m_s2,
    :initial_volume_m3));
    symbol_keywords=SH_LOW_PRESSURE_CASE_SYMBOLS)
register_network_component!("hydraulic_tank", fluid_case_constructor(HydraulicTank),
    identity_case_mapping((:pressure_Pa, :level_spec, :tank_area_m2, :volume_table_m3, :level_table_m, :interpolation,
    :extrapolation, :pipe_diameter_m, :loss_coefficient, :gravity_m_s2, :minimum_level_m, :initial_volume_m3));
    symbol_keywords=SH_LOW_PRESSURE_CASE_SYMBOLS)
register_network_component!("hydraulic_partially_filled_vertical_pipe_lp",
    fluid_case_constructor(HydraulicPartiallyFilledVerticalPipeLP), identity_case_mapping((:cross_section, :diameter_m,
    :area_m2, :hydraulic_diameter_m, :shape_factor, :length_m, :added_length_m, :minimum_volume_m3, :laminar_reynolds,
    :turbulent_reynolds, :roughness_m, :elevation_A_m, :elevation_B_m));
    symbol_keywords=SH_LOW_PRESSURE_CASE_SYMBOLS)
register_network_component!("hydraulic_fluid_sh", fluid_case_constructor(HydraulicFluidSH),
    identity_case_mapping((:fluid, :temperature_C, :density_kg_m3, :kinematic_viscosity_m2_s, :bulk_modulus_Pa,
    :trapped_air_fraction, :viscosity_derating_factor));
    symbol_keywords=SH_LOW_PRESSURE_CASE_SYMBOLS)

# 작업 510 2상 유체 고정·가변 용량 펌프.
const DISPLACEMENT_PUMP_2P_CASE_KEYS = (:nominal_viscosity_Pa_s, :area_m2, :loss_model, :nominal_speed_rad_s,
    :nominal_pressure_Pa, :volumetric_efficiency, :mechanical_efficiency, :no_load_torque_N_m, :pressure_table_Pa,
    :speed_table_rad_s, :volumetric_efficiency_table, :mechanical_efficiency_table, :volumetric_loss_table_m3_s,
    :mechanical_loss_table_N_m, :volumetric_efficiency_limits, :mechanical_efficiency_limits, :pressure_threshold_Pa,
    :speed_threshold_rad_s)
register_network_component!("fixed_displacement_pump_2p", fluid_case_constructor(FixedDisplacementPump2P),
    identity_case_mapping((:displacement_m3_rad, DISPLACEMENT_PUMP_2P_CASE_KEYS...)); symbol_keywords=(:loss_model,))
register_network_component!("variable_displacement_pump_2p", fluid_case_constructor(VariableDisplacementPump2P),
    identity_case_mapping((:nominal_displacement_m3_rad, :displacement_threshold_m3_rad, :displacement_table_m3_rad,
        DISPLACEMENT_PUMP_2P_CASE_KEYS...)); symbol_keywords=(:loss_model,))
register_network_component!("centrifugal_pump_2p", fluid_case_constructor(CentrifugalPump2P), identity_case_mapping((
        :area_m2, :parameterization, :nominal_flow_m3_s, :nominal_head_m, :nominal_power_W, :shutoff_head_m,
        :maximum_flow_m3_s, :reference_speed_rad_s, :threshold_fraction, :reference_density_kg_m3, :flows_m3_s,
        :heads_m, :powers_W, :speeds_rad_s, :diameter_ratio, :orientation));
    symbol_keywords=(:parameterization, :orientation))

# 작업 510c 2상 터보 기계.
register_network_component!("turbine_2p", fluid_case_constructor(Turbine2P), identity_case_mapping((
    :nominal_mass_flow_kg_s, :nominal_pressure_ratio, :efficiency, :mechanical_efficiency, :reference_pressure_Pa,
    :reference_temperature_K, :area_A_m2, :area_B_m2)))
register_network_component!("positive_displacement_compressor_2p",
    fluid_case_constructor(PositiveDisplacementCompressor2P), identity_case_mapping((:displacement_m3_rev,
        :polytropic_exponent, :nominal_volumetric_efficiency, :nominal_pressure_ratio, :mechanical_efficiency,
        :area_A_m2, :area_B_m2)))
register_network_component!("compressor_2p", fluid_case_constructor(Compressor2P), identity_case_mapping((
        :design_speed_rpm, :design_pressure_ratio, :design_mass_flow_kg_s, :efficiency_spec, :efficiency,
        :maximum_efficiency, :minimum_efficiency, :maximum_efficiency_mass_flow_kg_s,
        :maximum_efficiency_pressure_ratio, :spine_shape, :speed_line_spread, :speed_line_roundness,
        :orthogonal_flatness, :spine_flatness, :orthogonal_gradient, :spine_gradient, :reference_pressure_Pa,
        :reference_temperature_K, :mechanical_efficiency, :area_A_m2, :area_B_m2));
    symbol_keywords=(:efficiency_spec,))
