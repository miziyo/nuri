# 작업 310m Switched Reluctance Machine (3상, 다상)을 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("switched_reluctance_machine", SwitchedReluctanceMachine,
    (; phases=:phases, Nr=:rotor_poles, Rs=:resistance_Ohm, lambda_sat=:saturated_flux_Wb,
        Lmax=:aligned_inductance_H, Lmin=:unaligned_inductance_H, J=:inertia_kg_m2, lam=:damping_N_m_s_rad,
        w0=:initial_speed_rad_s, angular_position0=:initial_angle_rad, negative_current=:negative_current);
    symbol_keywords=(:negative_current,))
