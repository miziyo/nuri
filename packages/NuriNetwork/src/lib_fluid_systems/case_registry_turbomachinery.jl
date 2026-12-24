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

# 508a 열교환기: 쪽 키워드는 side_1_<키워드>, side_2_<키워드> 꼴, 나머지는 열전달 키워드다.
side_case_keywords(side, keywords) = Tuple(Symbol("side_$(side)_", keyword) for keyword in keywords)

const ENTU_TRANSFER_CASE_KEYWORDS = (:flow_arrangement, :cross_flow_arrangement, :shell_passes, :area_1_m2,
    :area_2_m2, :fouling_1_m2K_W, :fouling_2_m2K_W, :wall_resistance_K_W, :minimum_coefficient_1_W_m2K,
    :minimum_coefficient_2_W_m2K, :ntu_table, :ratio_table, :effectiveness_table)
const SPECIFIC_DISSIPATION_TRANSFER_CASE_KEYWORDS = (:mass_flow_1_table_kg_s, :mass_flow_2_table_kg_s,
    :dissipation_table_kW_K, :threshold_mass_flow_kg_s)
const HEAT_EXCHANGER_G_SIDE_CASE_KEYWORDS = (INTERFACE_CASE_KEYWORDS..., :threshold_kg_s,
    HEAT_EXCHANGER_FLOW_CASE_KEYWORDS...)
const HEAT_EXCHANGER_TL_SIDE_CASE_KEYWORDS = (INTERFACE_CASE_KEYWORDS..., HEAT_EXCHANGER_FLOW_CASE_KEYWORDS...)
const SPECIFIC_DISSIPATION_SIDE_CASE_KEYWORDS = (INTERFACE_CASE_KEYWORDS..., :threshold_kg_s,
    SPECIFIC_DISSIPATION_FLOW_CASE_KEYWORDS...)

function register_heat_exchanger!(kind, constructor, side_keywords, transfer_keywords, symbol_keywords)
    keywords = transfer_keywords
    for (side, side_keyword_list) in enumerate(side_keywords)
        keywords = (keywords..., side_case_keywords(side, side_keyword_list)...)
    end
    side_symbols = Symbol[]
    for side in eachindex(side_keywords)
        append!(side_symbols, side_case_keywords(side, (:loss_spec, :heat_spec)))
    end
    register_network_component!(kind, constructor, identity_case_mapping(keywords);
        symbol_keywords=(symbol_keywords..., side_symbols...))
    return nothing
end

const ENTU_SYMBOLS = (:flow_arrangement, :cross_flow_arrangement)
register_heat_exchanger!("heat_exchanger_g_g", HeatExchangerGG,
    (HEAT_EXCHANGER_G_SIDE_CASE_KEYWORDS, HEAT_EXCHANGER_G_SIDE_CASE_KEYWORDS), ENTU_TRANSFER_CASE_KEYWORDS,
    ENTU_SYMBOLS)
register_heat_exchanger!("heat_exchanger_tl_tl", HeatExchangerTLTL,
    (HEAT_EXCHANGER_TL_SIDE_CASE_KEYWORDS, HEAT_EXCHANGER_TL_SIDE_CASE_KEYWORDS), ENTU_TRANSFER_CASE_KEYWORDS,
    ENTU_SYMBOLS)
register_heat_exchanger!("heat_exchanger_g_tl", HeatExchangerGTL,
    (HEAT_EXCHANGER_G_SIDE_CASE_KEYWORDS, HEAT_EXCHANGER_TL_SIDE_CASE_KEYWORDS), ENTU_TRANSFER_CASE_KEYWORDS,
    ENTU_SYMBOLS)
register_heat_exchanger!("heat_exchanger_g", HeatExchangerG, (HEAT_EXCHANGER_G_SIDE_CASE_KEYWORDS,),
    ENTU_TRANSFER_CASE_KEYWORDS, ENTU_SYMBOLS)
register_heat_exchanger!("heat_exchanger_tl", HeatExchangerTL, (HEAT_EXCHANGER_TL_SIDE_CASE_KEYWORDS,),
    ENTU_TRANSFER_CASE_KEYWORDS, ENTU_SYMBOLS)
register_heat_exchanger!("specific_dissipation_heat_exchanger_g_g", SpecificDissipationHeatExchangerGG,
    (SPECIFIC_DISSIPATION_SIDE_CASE_KEYWORDS, SPECIFIC_DISSIPATION_SIDE_CASE_KEYWORDS),
    SPECIFIC_DISSIPATION_TRANSFER_CASE_KEYWORDS, ())
register_heat_exchanger!("specific_dissipation_heat_exchanger_tl_tl", SpecificDissipationHeatExchangerTLTL,
    (SPECIFIC_DISSIPATION_SIDE_CASE_KEYWORDS, SPECIFIC_DISSIPATION_SIDE_CASE_KEYWORDS),
    SPECIFIC_DISSIPATION_TRANSFER_CASE_KEYWORDS, ())
register_heat_exchanger!("specific_dissipation_heat_exchanger_g_tl", SpecificDissipationHeatExchangerGTL,
    (SPECIFIC_DISSIPATION_SIDE_CASE_KEYWORDS, SPECIFIC_DISSIPATION_SIDE_CASE_KEYWORDS),
    SPECIFIC_DISSIPATION_TRANSFER_CASE_KEYWORDS, ())
register_heat_exchanger!("specific_dissipation_heat_exchanger_g", SpecificDissipationHeatExchangerG,
    (SPECIFIC_DISSIPATION_SIDE_CASE_KEYWORDS,), SPECIFIC_DISSIPATION_TRANSFER_CASE_KEYWORDS, ())
register_heat_exchanger!("specific_dissipation_heat_exchanger_tl", SpecificDissipationHeatExchangerTL,
    (SPECIFIC_DISSIPATION_SIDE_CASE_KEYWORDS,), SPECIFIC_DISSIPATION_TRANSFER_CASE_KEYWORDS, ())

# 508b System-Level 열교환기: 키워드는 Julia 생성자와 같다 (쪽 번호가 이름 안에 있다, 예 mdot_nominal_1_kg_s).
const SYSTEM_LEVEL_CASE_KEYWORDS = Tuple(sort(collect(SYSTEM_LEVEL_KEYWORDS)))
register_network_component!("system_level_heat_exchanger_g_g", SystemLevelHeatExchangerGG,
    identity_case_mapping(SYSTEM_LEVEL_CASE_KEYWORDS); symbol_keywords=(:flow_arrangement,))
register_network_component!("system_level_heat_exchanger_tl_tl", SystemLevelHeatExchangerTLTL,
    identity_case_mapping(SYSTEM_LEVEL_CASE_KEYWORDS); symbol_keywords=(:flow_arrangement,))
register_network_component!("system_level_heat_exchanger_tl_g", SystemLevelHeatExchangerTLG,
    identity_case_mapping(SYSTEM_LEVEL_CASE_KEYWORDS); symbol_keywords=(:flow_arrangement,))

# 508c System-Level 열교환기 (MA-MA, TL-MA): 508b 키워드 + 습공기 쪽 키워드 (RH_in_nominal_2 등).
const SYSTEM_LEVEL_MA_CASE_KEYWORDS = Tuple(sort(collect(SYSTEM_LEVEL_MA_KEYWORDS)))
register_network_component!("system_level_heat_exchanger_ma_ma", SystemLevelHeatExchangerMAMA,
    identity_case_mapping(SYSTEM_LEVEL_MA_CASE_KEYWORDS); symbol_keywords=(:flow_arrangement,))
register_network_component!("system_level_heat_exchanger_tl_ma", SystemLevelHeatExchangerTLMA,
    identity_case_mapping(SYSTEM_LEVEL_MA_CASE_KEYWORDS); symbol_keywords=(:flow_arrangement,))

# 508e System-Level 2상 열교환기 (2P-2P, Condenser Evaporator 2P-TL, 2P-G, 2P-MA). 물성은 R-134a 기본 (케이스 파일은 매질을 바꾸지 않는다).
const SYSTEM_LEVEL_2P_SYMBOL_KEYWORDS = (:flow_arrangement, :outlet_spec_1, :inlet_spec_1, :inlet_spec_2,
    :pressure_spec_1, :pressure_spec_2)
register_network_component!("system_level_heat_exchanger_2p_2p", SystemLevelHeatExchanger2P2P,
    identity_case_mapping(Tuple(sort(collect(SYSTEM_LEVEL_2P2P_KEYWORDS))));
    symbol_keywords=SYSTEM_LEVEL_2P_SYMBOL_KEYWORDS)
register_network_component!("system_level_condenser_evaporator_2p_tl", SystemLevelCondenserEvaporator2PTL,
    identity_case_mapping(Tuple(sort(collect(SYSTEM_LEVEL_2PTL_KEYWORDS))));
    symbol_keywords=(:flow_arrangement, :outlet_spec_1, :inlet_spec_1, :pressure_spec_1))
register_network_component!("system_level_condenser_evaporator_2p_g", SystemLevelCondenserEvaporator2PG,
    identity_case_mapping(Tuple(sort(collect(SYSTEM_LEVEL_2PG_KEYWORDS))));
    symbol_keywords=(:flow_arrangement, :outlet_spec_1, :inlet_spec_1, :pressure_spec_1))
register_network_component!("system_level_condenser_evaporator_2p_ma", SystemLevelCondenserEvaporator2PMA,
    identity_case_mapping(Tuple(sort(collect(SYSTEM_LEVEL_2PMA_KEYWORDS))));
    symbol_keywords=(:flow_arrangement, :outlet_spec_1, :inlet_spec_1, :pressure_spec_1))

# 508c 판 열교환기 (TL-TL): 판 키워드 + 쪽 키워드 (side_1_…, side_2_…).
const PLATE_CASE_KEYWORDS = (:flow_arrangement, :plate_count, :plate_length_m, :plate_width_m, :plate_spacing_m,
    :corrugation, :enlargement_factor, :chevron_angle_deg, :depth_pitch_ratio, :plate_resistance,
    :plate_thickness_m, :plate_conductivity_W_mK, :port_area_m2)
const PLATE_SIDE_CASE_KEYWORDS = (:loss_spec, :friction_factor, :manifold_loss_coefficient, :heat_spec,
    :colburn_coefficients, :martin_coefficients, :fouling_m2K_W, :initial_pressure_Pa, :initial_temperature_K)
register_network_component!("plate_heat_exchanger_tl_tl", PlateHeatExchangerTLTL,
    identity_case_mapping((PLATE_CASE_KEYWORDS..., side_case_keywords(1, PLATE_SIDE_CASE_KEYWORDS)...,
        side_case_keywords(2, PLATE_SIDE_CASE_KEYWORDS)...));
    symbol_keywords=(:flow_arrangement, :corrugation, side_case_keywords(1, (:loss_spec, :heat_spec))...,
        side_case_keywords(2, (:loss_spec, :heat_spec))...))

# 508d 열교환기 (TL-MA): 쪽 기하 키워드는 앞에 tl_ (열액체 쪽 liquid), ma_ (습공기 쪽 air)를 붙인다.
const HEAT_EXCHANGER_GEOMETRY_CASE_KEYWORDS = (:flow_geometry, :tube_count, :tube_length_m, :tube_cross_section,
    :tube_diameter_m, :tube_flow_area_m2, :tube_wetted_perimeter_m, :tube_heat_perimeter_m, :pressure_loss_spec,
    :loss_coefficient, :local_loss_spec, :added_length_m, :local_loss_coefficient, :roughness_m, :laminar_reynolds,
    :turbulent_reynolds, :shape_factor, :heat_spec, :colburn_coefficients, :heat_roughness_m, :heat_laminar_reynolds,
    :heat_turbulent_reynolds, :laminar_nusselt, :bank_arrangement, :bank_rows, :bank_tubes_per_row, :bank_width_m,
    :bank_tube_diameter_m, :bank_longitudinal_pitch_m, :bank_transverse_pitch_m, :bank_loss_spec, :euler_number,
    :bank_heat_spec, :bank_colburn_coefficients, :generic_flow_area_m2, :generic_heat_area_m2, :generic_volume_m3,
    :generic_loss_coefficient, :generic_colburn_coefficients, :fouling_m2K_W, :fin_area_m2, :fin_efficiency,
    :port_area_m2)
const HEAT_EXCHANGER_GEOMETRY_SYMBOL_KEYWORDS = (:flow_geometry, :tube_cross_section, :pressure_loss_spec,
    :local_loss_spec, :heat_spec, :bank_arrangement, :bank_loss_spec, :bank_heat_spec)
const HEAT_EXCHANGER_TL_MA_CASE_KEYWORDS = (:flow_arrangement, :cross_flow_arrangement, :wall_resistance_K_W,
    :liquid_initial_pressure_Pa, :liquid_initial_temperature_K, :saturation_humidity, :condensation_time_constant_s,
    :initial_pressure_Pa, :initial_temperature_K, :humidity_spec, :initial_humidity)
const HEAT_EXCHANGER_TL_MA_SIDE_PREFIXES = ("tl_" => :liquid, "ma_" => :air)

"""
    heat_exchanger_tl_ma_from_case(; keywords...)

열액체와 습공기 사이의 열교환기 (TL-MA)를 케이스 키워드로 만든다. 키워드 tl_…는 열액체 쪽, ma_…는 습공기 쪽
기하 (`heat_exchanger_geometry`)로, 나머지는 `HeatExchangerTLMA`로 보낸다.
"""
function heat_exchanger_tl_ma_from_case(; keywords...)
    top, sides = split_side_keywords(keywords, HEAT_EXCHANGER_TL_MA_SIDE_PREFIXES)
    return HeatExchangerTLMA(; top..., liquid=(; sides[:liquid]...), air=(; sides[:air]...))
end

# 케이스 키워드를 쪽 앞말 (prefix => 쪽 이름)로 나눈다. 앞말이 없는 키는 top에 남는다.
function split_side_keywords(keywords, prefixes)
    sides = Dict(side => Pair{Symbol, Any}[] for (_, side) in prefixes)
    top = Pair{Symbol, Any}[]
    for (keyword, value) in keywords
        name = String(keyword)
        index = findfirst(prefix -> startswith(name, first(prefix)), prefixes)
        if index === nothing
            push!(top, keyword => value)
        else
            prefix, side = prefixes[index]
            push!(sides[side], Symbol(name[(length(prefix) + 1):end]) => value)
        end
    end
    return top, sides
end

register_network_component!("heat_exchanger_tl_ma", heat_exchanger_tl_ma_from_case,
    identity_case_mapping((HEAT_EXCHANGER_TL_MA_CASE_KEYWORDS...,
        (Symbol(prefix, keyword) for (prefix, _) in HEAT_EXCHANGER_TL_MA_SIDE_PREFIXES
            for keyword in HEAT_EXCHANGER_GEOMETRY_CASE_KEYWORDS)...));
    symbol_keywords=(:flow_arrangement, :cross_flow_arrangement, :humidity_spec,
        (Symbol(prefix, keyword) for (prefix, _) in HEAT_EXCHANGER_TL_MA_SIDE_PREFIXES
            for keyword in HEAT_EXCHANGER_GEOMETRY_SYMBOL_KEYWORDS)...))

# 508e Condenser Evaporator (2P-G): 쪽 기하 키워드는 앞에 tp_ (2상 쪽 two_phase), g_ (기체 쪽 gas)를 붙인다.
# 물성은 R-134a가 아니라 회로망의 2상 유체 설정을 따른다.
const CONDENSER_EVAPORATOR_2PG_CASE_KEYWORDS = (:flow_arrangement, :cross_flow_arrangement, :wall_resistance_K_W,
    :mixture_coefficients, :energy_spec, :initial_pressure_Pa, :initial_temperature_K, :initial_quality,
    :initial_enthalpy_J_kg, :gas_initial_pressure_Pa, :gas_initial_temperature_K)
const CONDENSER_EVAPORATOR_2PG_SIDE_PREFIXES = ("tp_" => :two_phase, "g_" => :gas)

"""
    condenser_evaporator_2p_g_from_case(; keywords...)

Condenser Evaporator (2P-G)를 케이스 키워드로 만든다. 키워드 tp_…는 2상 쪽, g_…는 기체 쪽 기하
(`heat_exchanger_geometry`)로, 나머지는 `CondenserEvaporator2PG`로 보낸다.
"""
function condenser_evaporator_2p_g_from_case(; keywords...)
    top, sides = split_side_keywords(keywords, CONDENSER_EVAPORATOR_2PG_SIDE_PREFIXES)
    return CondenserEvaporator2PG(; top..., two_phase=(; sides[:two_phase]...), gas=(; sides[:gas]...))
end

register_network_component!("condenser_evaporator_2p_g", condenser_evaporator_2p_g_from_case,
    identity_case_mapping((CONDENSER_EVAPORATOR_2PG_CASE_KEYWORDS...,
        (Symbol(prefix, keyword) for (prefix, _) in CONDENSER_EVAPORATOR_2PG_SIDE_PREFIXES
            for keyword in HEAT_EXCHANGER_GEOMETRY_CASE_KEYWORDS)...));
    symbol_keywords=(:flow_arrangement, :cross_flow_arrangement, :energy_spec,
        (Symbol(prefix, keyword) for (prefix, _) in CONDENSER_EVAPORATOR_2PG_SIDE_PREFIXES
            for keyword in HEAT_EXCHANGER_GEOMETRY_SYMBOL_KEYWORDS)...))

const CONDENSER_EVAPORATOR_TL2P_CASE_KEYWORDS = (:flow_arrangement, :cross_flow_arrangement, :wall_resistance_K_W,
    :mixture_coefficients, :liquid_initial_pressure_Pa, :liquid_initial_temperature_K, :energy_spec,
    :initial_pressure_Pa, :initial_temperature_K, :initial_quality, :initial_enthalpy_J_kg)
const CONDENSER_EVAPORATOR_TL2P_SIDE_PREFIXES = ("tl_" => :liquid, "tp_" => :two_phase)

"""
    condenser_evaporator_tl_2p_from_case(; keywords...)

Condenser Evaporator (TL-2P)를 케이스 키워드로 만든다. 키워드 tl_…는 열액체 쪽, tp_…는 2상 쪽 기하
(`heat_exchanger_geometry`)로, 나머지는 `CondenserEvaporatorTL2P`로 보낸다.
"""
function condenser_evaporator_tl_2p_from_case(; keywords...)
    top, sides = split_side_keywords(keywords, CONDENSER_EVAPORATOR_TL2P_SIDE_PREFIXES)
    return CondenserEvaporatorTL2P(; top..., liquid=(; sides[:liquid]...), two_phase=(; sides[:two_phase]...))
end

register_network_component!("condenser_evaporator_tl_2p", condenser_evaporator_tl_2p_from_case,
    identity_case_mapping((CONDENSER_EVAPORATOR_TL2P_CASE_KEYWORDS...,
        (Symbol(prefix, keyword) for (prefix, _) in CONDENSER_EVAPORATOR_TL2P_SIDE_PREFIXES
            for keyword in HEAT_EXCHANGER_GEOMETRY_CASE_KEYWORDS)...));
    symbol_keywords=(:flow_arrangement, :cross_flow_arrangement, :energy_spec,
        (Symbol(prefix, keyword) for (prefix, _) in CONDENSER_EVAPORATOR_TL2P_SIDE_PREFIXES
            for keyword in HEAT_EXCHANGER_GEOMETRY_SYMBOL_KEYWORDS)...))

const CONDENSER_EVAPORATOR_2PMA_CASE_KEYWORDS = (:flow_arrangement, :cross_flow_arrangement, :wall_resistance_K_W,
    :mixture_coefficients, :energy_spec, :initial_pressure_Pa, :initial_temperature_K, :initial_quality,
    :initial_enthalpy_J_kg, :air_initial_pressure_Pa, :air_initial_temperature_K, :humidity_spec, :initial_humidity,
    :saturation_humidity, :condensation_time_constant_s)
const CONDENSER_EVAPORATOR_2PMA_SIDE_PREFIXES = ("tp_" => :two_phase, "ma_" => :air)

"""
    condenser_evaporator_2p_ma_from_case(; keywords...)

Condenser Evaporator (2P-MA)를 케이스 키워드로 만든다. 키워드 tp_…는 2상 쪽, ma_…는 습공기 쪽 기하
(`heat_exchanger_geometry`)로, 나머지는 `CondenserEvaporator2PMA`로 보낸다.
"""
function condenser_evaporator_2p_ma_from_case(; keywords...)
    top, sides = split_side_keywords(keywords, CONDENSER_EVAPORATOR_2PMA_SIDE_PREFIXES)
    return CondenserEvaporator2PMA(; top..., two_phase=(; sides[:two_phase]...), air=(; sides[:air]...))
end

register_network_component!("condenser_evaporator_2p_ma", condenser_evaporator_2p_ma_from_case,
    identity_case_mapping((CONDENSER_EVAPORATOR_2PMA_CASE_KEYWORDS...,
        (Symbol(prefix, keyword) for (prefix, _) in CONDENSER_EVAPORATOR_2PMA_SIDE_PREFIXES
            for keyword in HEAT_EXCHANGER_GEOMETRY_CASE_KEYWORDS)...));
    symbol_keywords=(:flow_arrangement, :cross_flow_arrangement, :energy_spec, :humidity_spec,
        (Symbol(prefix, keyword) for (prefix, _) in CONDENSER_EVAPORATOR_2PMA_SIDE_PREFIXES
            for keyword in HEAT_EXCHANGER_GEOMETRY_SYMBOL_KEYWORDS)...))

const PLATE_CONDENSER_EVAPORATOR_CASE_KEYWORDS = (PLATE_CASE_KEYWORDS..., :mixture_coefficients,
    :liquid_initial_pressure_Pa, :liquid_initial_temperature_K, :energy_spec, :initial_pressure_Pa,
    :initial_temperature_K, :initial_quality, :initial_enthalpy_J_kg)
const PLATE_CONDENSER_EVAPORATOR_SIDE_KEYWORDS = (:loss_spec, :friction_factor, :manifold_loss_coefficient,
    :heat_spec, :colburn_coefficients, :martin_coefficients, :fouling_m2K_W)
const PLATE_CONDENSER_EVAPORATOR_SIDE_PREFIXES = ("tl_" => :liquid, "tp_" => :two_phase)

"""
    plate_condenser_evaporator_tl_2p_from_case(; keywords...)

Plate Condenser Evaporator (TL-2P)를 케이스 키워드로 만든다. 키워드 tl_…는 열액체 쪽, tp_…는 2상 쪽 판 유동
키워드로, 나머지는 `PlateCondenserEvaporatorTL2P`로 보낸다.
"""
function plate_condenser_evaporator_tl_2p_from_case(; keywords...)
    top, sides = split_side_keywords(keywords, PLATE_CONDENSER_EVAPORATOR_SIDE_PREFIXES)
    return PlateCondenserEvaporatorTL2P(; top..., liquid=(; sides[:liquid]...), two_phase=(; sides[:two_phase]...))
end

register_network_component!("plate_condenser_evaporator_tl_2p", plate_condenser_evaporator_tl_2p_from_case,
    identity_case_mapping((PLATE_CONDENSER_EVAPORATOR_CASE_KEYWORDS...,
        (Symbol(prefix, keyword) for (prefix, _) in PLATE_CONDENSER_EVAPORATOR_SIDE_PREFIXES
            for keyword in PLATE_CONDENSER_EVAPORATOR_SIDE_KEYWORDS)...));
    symbol_keywords=(:flow_arrangement, :corrugation, :energy_spec,
        (Symbol(prefix, keyword) for (prefix, _) in PLATE_CONDENSER_EVAPORATOR_SIDE_PREFIXES
            for keyword in (:loss_spec, :heat_spec))...))

const COOLING_TOWER_TL_MA_CASE_KEYWORDS = (:flow_arrangement, :capacity_spec, :nominal_mass_flow_kg_s,
    :nominal_volumetric_flow_m3_h, :nominal_tower_heat_W, :nominal_evaporator_heat_W, :nominal_inlet_temperature_K,
    :nominal_outlet_temperature_K, :basin, :basin_area_m2, :area_A1_m2, :area_B1_m2, :drift_fraction,
    :auto_replenish, :makeup_temperature_K, :nominal_initial_temperature, :initial_temperature_K, :initial_level_m,
    :gravity_m_s2, :air_flow_spec, :nominal_fan_power_W, :humidity_spec, :full_nominal_condition,
    :nominal_air_flow_spec, :nominal_air_mass_flow_kg_s, :nominal_air_volumetric_flow_m3_s, :nominal_air_pressure_Pa,
    :nominal_air_temperature_K, :nominal_humidity_spec, :nominal_humidity, :saturation_humidity)

register_network_component!("cooling_tower_tl_ma", CoolingTowerTLMA,
    identity_case_mapping(COOLING_TOWER_TL_MA_CASE_KEYWORDS);
    symbol_keywords=(:flow_arrangement, :capacity_spec, :air_flow_spec, :humidity_spec, :nominal_air_flow_spec,
        :nominal_humidity_spec))
