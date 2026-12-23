# 작업 506, 506b, 507: 터보 기계와 열교환기 열전달·인터페이스 부품을 케이스 파일 (CLI) 부품 type으로 등록한다.
# 케이스 키는 Julia 생성자의 키워드 이름과 같다 (Simscape 원본이 보호되어 내부 매개변수 이름을 확인할 수 없다).
# 값은 SI 단위다. 문자열 값을 받는 선택 키워드는 Symbol로 바꾼다.

# 키 이름과 키워드 이름이 같은 대응표를 만든다.
function identity_case_mapping(keywords)
    return NamedTuple{Tuple(keywords)}(Tuple(keywords))
end

const COMPRESSOR_CASE_KEYWORDS = (:parameterization, :design_speed_rpm, :design_pressure_ratio, :design_mass_flow_kg_s,
    :efficiency_spec, :efficiency, :maximum_efficiency, :minimum_efficiency, :maximum_efficiency_mass_flow_kg_s,
    :maximum_efficiency_pressure_ratio, :spine_shape, :speed_line_spread, :speed_line_roundness, :orthogonal_flatness,
    :spine_flatness, :orthogonal_gradient, :spine_gradient, :reference_pressure_Pa, :reference_temperature_K,
    :mechanical_efficiency, :area_A_m2, :area_B_m2)
const TURBINE_CASE_KEYWORDS = (:nominal_mass_flow_kg_s, :nominal_pressure_ratio, :efficiency, :mechanical_efficiency,
    :reference_pressure_Pa, :reference_temperature_K, :area_A_m2, :area_B_m2)
const FAN_CASE_KEYWORDS = (:nominal_flow_rate_m3_s, :nominal_pressure_Pa, :nominal_efficiency, :maximum_pressure_Pa,
    :maximum_flow_rate_m3_s, :reference_speed_rpm, :speed_threshold_factor, :diameter_ratio, :orientation, :area_A_m2,
    :area_B_m2)
const DISPLACEMENT_CASE_KEYWORDS = (:displacement_m3_rev, :thermodynamic_model, :polytropic_exponent,
    :isentropic_efficiency, :nominal_volumetric_efficiency, :nominal_pressure_ratio, :nominal_inlet_temperature_K,
    :mechanical_efficiency, :area_A_m2, :area_B_m2)
const EJECTOR_CASE_KEYWORDS = (:throat_area_m2, :nozzle_area_ratio, :mixing_area_ratio, :minimum_secondary_area_ratio,
    :primary_loss, :secondary_loss, :expansion_loss, :mixing_loss, :area_A_m2, :area_B_m2, :area_S_m2)

register_network_component!("compressor_g", CompressorG, identity_case_mapping(COMPRESSOR_CASE_KEYWORDS);
    symbol_keywords=(:parameterization, :efficiency_spec))
register_network_component!("turbine_g", TurbineG, identity_case_mapping(TURBINE_CASE_KEYWORDS))
register_network_component!("fan_g", FanG, identity_case_mapping(FAN_CASE_KEYWORDS))
register_network_component!("positive_displacement_compressor_g", PositiveDisplacementCompressorG,
    identity_case_mapping(DISPLACEMENT_CASE_KEYWORDS); symbol_keywords=(:thermodynamic_model,))
register_network_component!("ejector_g", EjectorG, identity_case_mapping(EJECTOR_CASE_KEYWORDS))

register_network_component!("compressor_ma", CompressorMA, identity_case_mapping(COMPRESSOR_CASE_KEYWORDS);
    symbol_keywords=(:parameterization, :efficiency_spec))
register_network_component!("turbine_ma", TurbineMA, identity_case_mapping(TURBINE_CASE_KEYWORDS))
register_network_component!("fan_ma", FanMA, identity_case_mapping(FAN_CASE_KEYWORDS))
register_network_component!("positive_displacement_compressor_ma", PositiveDisplacementCompressorMA,
    identity_case_mapping((DISPLACEMENT_CASE_KEYWORDS..., :nominal_inlet_relative_humidity,
        :nominal_inlet_pressure_Pa)); symbol_keywords=(:thermodynamic_model,))
register_network_component!("ejector_ma", EjectorMA, identity_case_mapping(EJECTOR_CASE_KEYWORDS))

register_network_component!("entu_heat_transfer", ENTUHeatTransfer,
    identity_case_mapping((:flow_arrangement, :cross_flow_arrangement, :shell_passes, :area_1_m2, :area_2_m2,
        :fouling_1_m2K_W, :fouling_2_m2K_W, :wall_resistance_K_W, :minimum_coefficient_1_W_m2K,
        :minimum_coefficient_2_W_m2K, :ntu_table, :ratio_table, :effectiveness_table));
    symbol_keywords=(:flow_arrangement, :cross_flow_arrangement))
register_network_component!("specific_dissipation_heat_transfer", SpecificDissipationHeatTransfer,
    identity_case_mapping((:mass_flow_1_table_kg_s, :mass_flow_2_table_kg_s, :dissipation_table_kW_K,
        :threshold_mass_flow_kg_s)))

const HEAT_EXCHANGER_FLOW_CASE_KEYWORDS = (:area_m2, :hydraulic_diameter_m, :laminar_reynolds, :turbulent_reynolds,
    :loss_spec, :loss_coefficient, :length_m, :added_length_m, :roughness_m, :shape_factor, :friction_reynolds,
    :friction_factors, :euler_reynolds, :euler_numbers, :heat_spec, :heat_coefficient_W_m2K, :heat_transfer_area_m2,
    :heat_transfer_length_m, :laminar_nusselt, :colburn_reynolds, :colburn_factors, :nusselt_reynolds,
    :nusselt_prandtl, :nusselt_table)
const SPECIFIC_DISSIPATION_FLOW_CASE_KEYWORDS = (:area_m2, :mass_flows_kg_s, :pressure_drops_Pa,
    :reference_temperature_K, :reference_pressure_Pa)
const INTERFACE_CASE_KEYWORDS = (:volume_m3, :initial_pressure_Pa, :initial_temperature_K)

register_network_component!("heat_exchanger_interface_g", HeatExchangerInterfaceG,
    identity_case_mapping((INTERFACE_CASE_KEYWORDS..., :threshold_kg_s, HEAT_EXCHANGER_FLOW_CASE_KEYWORDS...));
    symbol_keywords=(:loss_spec, :heat_spec))
register_network_component!("heat_exchanger_interface_tl", HeatExchangerInterfaceTL,
    identity_case_mapping((INTERFACE_CASE_KEYWORDS..., HEAT_EXCHANGER_FLOW_CASE_KEYWORDS...));
    symbol_keywords=(:loss_spec, :heat_spec))
register_network_component!("specific_dissipation_heat_exchanger_interface_g", SpecificDissipationHeatExchangerInterfaceG,
    identity_case_mapping((INTERFACE_CASE_KEYWORDS..., :threshold_kg_s, SPECIFIC_DISSIPATION_FLOW_CASE_KEYWORDS...)))
register_network_component!("specific_dissipation_heat_exchanger_interface_tl",
    SpecificDissipationHeatExchangerInterfaceTL,
    identity_case_mapping((INTERFACE_CASE_KEYWORDS..., :threshold_kg_s, SPECIFIC_DISSIPATION_FLOW_CASE_KEYWORDS...)))
