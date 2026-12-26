# 작업 400·401의 오리피스와 유량 계수 밸브. 키 이름과 SI 단위는 생성자와 같다.
# 유체 시스템의 공통 변환을 사용해 문자열 선택과 표의 행·열 순서를 보존한다.

register_network_component!("orifice_il", fluid_case_constructor(OrificeIL),
    identity_case_mapping((
        :orifice_type, :parameterization, :area_m2, :discharge_coefficient, :critical_reynolds, :port_area_m2,
        :pressure_recovery, :closed_position_m, :opening_orientation, :travel_m, :maximum_area_m2,
        :leakage_area_m2, :smoothing_factor, :opening_table_m, :area_table_m2, :pressure_drop_table_Pa,
        :flow_table_m3_s, :extrapolation));
    symbol_keywords=(:orifice_type, :parameterization, :opening_orientation, :extrapolation))

register_network_component!("spool_orifice_il", fluid_case_constructor(SpoolOrificeIL),
    identity_case_mapping((
        :geometry, :hole_diameter_m, :hole_count, :slot_width_m, :maximum_opening_m, :closed_position_m,
        :opening_orientation, :leakage_area_m2, :smoothing_factor, :discharge_coefficient, :critical_reynolds,
        :port_area_m2, :pressure_recovery));
    symbol_keywords=(:geometry, :opening_orientation))

register_network_component!("variable_overlapping_orifice_il", fluid_case_constructor(VariableOverlappingOrificeIL),
    identity_case_mapping((
        :sleeve_hole_diameter_m, :spool_hole_diameter_m, :hole_count, :closed_position_m, :opening_orientation,
        :leakage_area_m2, :smoothing_factor, :discharge_coefficient, :critical_reynolds, :port_area_m2,
        :pressure_recovery));
    symbol_keywords=(:opening_orientation,))

register_network_component!("annular_leakage_il", fluid_case_constructor(AnnularLeakageIL),
    identity_case_mapping((
        :inner_diameter_m, :outer_diameter_m, :length_m, :eccentricity_ratio)))

register_network_component!("fixed_orifice_h", fluid_case_constructor(FixedOrificeH),
    identity_case_mapping((
        :area_m2, :discharge_coefficient, :laminar_spec, :laminar_pressure_ratio, :critical_reynolds));
    symbol_keywords=(:laminar_spec,))

register_network_component!("variable_orifice_h", fluid_case_constructor(VariableOrificeH),
    identity_case_mapping((
        :parameterization, :maximum_area_m2, :maximum_opening_m, :leakage_area_m2, :initial_opening_m,
        :opening_orientation, :opening_table_m, :area_table_m2, :pressure_drop_table_Pa, :flow_table_m3_s,
        :extrapolation, :discharge_coefficient, :laminar_spec, :laminar_pressure_ratio, :critical_reynolds));
    symbol_keywords=(:parameterization, :opening_orientation, :extrapolation, :laminar_spec))

register_network_component!("fixed_orifice_empirical_h", fluid_case_constructor(FixedOrificeEmpiricalH),
    identity_case_mapping((
        :pressure_drop_table_Pa, :flow_table_m3_s, :extrapolation));
    symbol_keywords=(:extrapolation,))

register_network_component!("fixed_orifice_with_fluid_inertia_h", fluid_case_constructor(FixedOrificeWithFluidInertiaH),
    identity_case_mapping((
        :area_m2, :discharge_coefficient, :laminar_spec, :laminar_pressure_ratio, :critical_reynolds,
        :length_m, :initial_flow_rate_m3_s));
    symbol_keywords=(:laminar_spec,))

register_network_component!("annular_orifice_h", fluid_case_constructor(AnnularOrificeH),
    identity_case_mapping((
        :radius_m, :clearance_m, :length_m, :eccentricity_ratio)))

register_network_component!("journal_bearing_pressure_fed_h", fluid_case_constructor(JournalBearingPressureFedH),
    identity_case_mapping((
        :diameter_m, :clearance_m, :length_m, :groove_width_m, :eccentricity_ratio)))

register_network_component!("orifice_variable_area_round_holes_h", fluid_case_constructor(OrificeVariableAreaRoundHolesH),
    identity_case_mapping((
        :hole_diameter_m, :hole_count, :leakage_area_m2, :initial_opening_m, :opening_orientation,
        :discharge_coefficient, :laminar_spec, :laminar_pressure_ratio, :critical_reynolds));
    symbol_keywords=(:opening_orientation, :laminar_spec))

register_network_component!("orifice_variable_area_slot_h", fluid_case_constructor(OrificeVariableAreaSlotH),
    identity_case_mapping((
        :slot_width_m, :leakage_area_m2, :initial_opening_m, :opening_orientation, :discharge_coefficient,
        :laminar_spec, :laminar_pressure_ratio, :critical_reynolds));
    symbol_keywords=(:opening_orientation, :laminar_spec))

register_network_component!("variable_orifice_between_round_holes_h", fluid_case_constructor(VariableOrificeBetweenRoundHolesH),
    identity_case_mapping((
        :hole_diameter_m, :leakage_area_m2, :initial_opening_m, :opening_orientation, :discharge_coefficient,
        :laminar_spec, :laminar_pressure_ratio, :critical_reynolds));
    symbol_keywords=(:opening_orientation, :laminar_spec))

register_network_component!("orifice_g", fluid_case_constructor(OrificeG),
    identity_case_mapping((
        :port_area_m2, :discharge_coefficient, :laminar_pressure_ratio, :orifice_type, :parameterization,
        :area_m2, :closed_position_m, :opening_orientation, :travel_m, :maximum_area_m2, :leakage_area_m2,
        :smoothing_factor, :opening_table_m, :area_table_m2));
    symbol_keywords=(:orifice_type, :parameterization, :opening_orientation))

register_network_component!("orifice_tl", fluid_case_constructor(OrificeTL),
    identity_case_mapping((
        :port_area_m2, :discharge_coefficient, :critical_reynolds, :pressure_recovery, :orifice_type,
        :parameterization, :area_m2, :closed_position_m, :opening_orientation, :travel_m, :maximum_area_m2,
        :leakage_area_m2, :smoothing_factor, :opening_table_m, :area_table_m2));
    symbol_keywords=(:orifice_type, :parameterization, :opening_orientation))

register_network_component!("orifice_ma", fluid_case_constructor(OrificeMA),
    identity_case_mapping((
        :port_area_m2, :discharge_coefficient, :laminar_pressure_ratio, :orifice_type, :parameterization,
        :area_m2, :closed_position_m, :opening_orientation, :travel_m, :maximum_area_m2, :leakage_area_m2,
        :smoothing_factor, :opening_table_m, :area_table_m2));
    symbol_keywords=(:orifice_type, :parameterization, :opening_orientation))

register_network_component!("orifice_2p", fluid_case_constructor(Orifice2P),
    identity_case_mapping((
        :port_area_m2, :discharge_coefficient, :laminar_pressure_ratio, :pressure_recovery, :orifice_type,
        :parameterization, :area_m2, :closed_position_m, :opening_orientation, :travel_m, :maximum_area_m2,
        :leakage_area_m2, :smoothing_factor, :opening_table_m, :area_table_m2));
    symbol_keywords=(:orifice_type, :parameterization, :opening_orientation))

register_network_component!("flow_coefficient_valve_tl", fluid_case_constructor(FlowCoefficientValveTL),
    identity_case_mapping((
        :flow_coefficient, :maximum_coefficient, :leakage_coefficient, :characteristic, :rangeability,
        :opening_table, :coefficient_table, :port_area_m2, :discharge_coefficient, :critical_reynolds,
        :smoothing_factor));
    symbol_keywords=(:flow_coefficient, :characteristic))
