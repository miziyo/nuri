# 작업 310i 자기 회로 소자를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("nonlinear_reluctance", NonlinearReluctance,
    (; parameterization=:parameterization, l_eff=:path_length_m, s_eff=:area_m2, H_vector=:field_strengths_A_m,
        B_vector=:flux_densities_T, mur=:relative_permeability, B_sat=:saturation_flux_density_T);
    symbol_keywords=(:parameterization,))
register_network_component!("eddy_current", EddyCurrent,
    (; G_eddy=:conductance_S, R=:series_reluctance_1_H, P=:parallel_permeance_H, phi0=:initial_loop_flux_Wb))
