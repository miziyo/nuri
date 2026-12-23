# 작업 311v Nonlinear Transformer, Three-Winding Nonlinear Transformer를 케이스 파일 (CLI) 부품 type으로 등록한다.
# 키는 생성자 키워드와 같다 (자화 키워드 포함).

const EE_MAGNETIZATION_KEYS = (:parameterization, :inductance_H, :saturated_inductance_H, :saturation_flux_Wb,
    :currents_A, :fluxes_Wb, :field_strengths_A_m, :flux_densities_T, :path_length_m, :area_m2, :initial_spec,
    :initial_current_A, :initial_flux_Wb, :magnetizing_resistance_Ohm, :interpolation, :anhysteretic_gradient_T_m_A,
    :anhysteretic_flux_density_T, :anhysteretic_field_strength_A_m, :reversible_coefficient, :bulk_coupling_A_m,
    :interdomain_coupling, :initial_flux_density_T, :initial_field_strength_A_m)

const EE_NONLINEAR_TRANSFORMER_KEYS = (:primary_turns, :secondary_turns, :winding_parameterization,
    :combined_resistance_Ohm, :combined_leakage_inductance_H, :combined_parasitic_conductance_S,
    :combined_initial_current_A, :primary_resistance_Ohm, :primary_leakage_inductance_H,
    :primary_parasitic_conductance_S, :primary_initial_current_A, :secondary_resistance_Ohm,
    :secondary_leakage_inductance_H, :secondary_parasitic_conductance_S, :secondary_initial_current_A,
    EE_MAGNETIZATION_KEYS...)

register_network_component!("nonlinear_transformer", NonlinearTransformer,
    NamedTuple{EE_NONLINEAR_TRANSFORMER_KEYS}(EE_NONLINEAR_TRANSFORMER_KEYS);
    symbol_keywords=(:winding_parameterization, :parameterization, :initial_spec, :interpolation))

const EE_THREE_WINDING_NONLINEAR_KEYS = (:primary_turns, :secondary_turns, :tertiary_turns, :primary_resistance_Ohm,
    :primary_leakage_inductance_H, :primary_parasitic_conductance_S, :primary_initial_current_A,
    :secondary_resistance_Ohm, :secondary_leakage_inductance_H, :secondary_parasitic_conductance_S,
    :secondary_initial_current_A, :tertiary_resistance_Ohm, :tertiary_leakage_inductance_H,
    :tertiary_parasitic_conductance_S, :tertiary_initial_current_A, EE_MAGNETIZATION_KEYS...)

register_network_component!("three_winding_nonlinear_transformer", ThreeWindingNonlinearTransformer,
    NamedTuple{EE_THREE_WINDING_NONLINEAR_KEYS}(EE_THREE_WINDING_NONLINEAR_KEYS);
    symbol_keywords=(:parameterization, :initial_spec, :interpolation))
