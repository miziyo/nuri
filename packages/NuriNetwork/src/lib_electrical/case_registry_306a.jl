# 작업 306a 결합 인덕터와 열 모델을 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("mutual_inductor_electrical", EEMutualInductor,
    (; L1=:L1_H, L2=:L2_H, k=:coupling, R=:series_resistance_Ohm, G=:parallel_conductance_S,
        i1=:initial_current_1_A, i2=:initial_current_2_A))
register_network_component!("three_winding_mutual_inductor", ThreeWindingMutualInductor,
    (; L=:inductances_H, K=:couplings, i0=:initial_currents_A))
register_network_component!("thermal_resistor_electrical", EEThermalResistor, (; R=:resistance_K_W))
register_network_component!("cauer_thermal_model", CauerThermalModel,
    (; R=:resistances_K_W, tau=:time_constants_s, T0=:initial_temperatures_K))
register_network_component!("foster_thermal_model", FosterThermalModel,
    (; R=:resistances_K_W, tau=:time_constants_s, dT0=:initial_temperature_differences_K))
register_network_component!("heatsink", Heatsink,
    (; parameterization=:parameterization, convection=:convection, H=:fin_height_m, t=:fin_thickness_m,
        d=:fin_depth_m, b=:fin_gap_m, N=:fin_count, k=:fin_conductivity_W_m_K, dT=:temperature_rises_K,
        v=:flow_speeds_m_s, Q=:heat_dissipated_W, Q_forced=:heat_dissipated_forced_W,
        h=:heat_transfer_coefficients_W_m2_K, h_forced=:heat_transfer_coefficients_forced_W_m2_K,
        h_eff=:efficiency_coefficients_W_m2_K, eff=:fin_efficiencies_percent, A=:total_area_m2,
        nu=:kinematic_viscosity_m2_s, alpha=:thermal_diffusivity_m2_s, k_fluid=:fluid_conductivity_W_m_K,
        beta=:expansion_coefficient_1_K, mass=:mass_kg, cp=:specific_heat_J_kg_K, T0=:initial_temperature_K,
        split_resistance=:split_resistance);
    symbol_keywords=(:parameterization, :convection))
