# 작업 310g Nonlinear Inductor를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("nonlinear_inductor", NonlinearInductor,
    (; parameterization=:parameterization, Nw=:turns, L=:inductance_H, Lsat=:saturated_inductance_H,
        magnetic_flux_saturation=:saturation_flux_Wb, current_vector=:currents_A, flux_vector=:fluxes_Wb,
        H_vector=:field_strengths_A_m, B_vector=:flux_densities_T, le=:path_length_m, Ae=:area_m2,
        Gp=:parasitic_conductance_S, initial_spec=:initial_spec, i0=:initial_current_A, phi0=:initial_flux_Wb,
        interpolation_option=:interpolation, dBdH0=:anhysteretic_gradient_T_m_A, B1=:anhysteretic_flux_density_T,
        H1=:anhysteretic_field_strength_A_m, c=:reversible_coefficient, K=:bulk_coupling_A_m,
        alpha=:interdomain_coupling, B0=:initial_flux_density_T, H0=:initial_field_strength_A_m);
    symbol_keywords=(:parameterization, :initial_spec, :interpolation))
