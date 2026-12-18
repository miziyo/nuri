# 작업 310b·310e 3상 동기 기계 (PMSM, Synchronous Reluctance Machine, BLDC)를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("pmsm", PMSM,
    (; winding=:winding, zero_sequence=:zero_sequence, N=:pole_pairs, flux_spec=:flux_spec, PM=:flux_linkage_Wb,
        kt=:torque_constant_N_m_A, ke=:back_emf_constant_V_s_rad, stator_spec=:stator_spec, Ld=:d_inductance_H,
        Lq=:q_inductance_H, L0=:zero_inductance_H, Ls=:self_inductance_H, Lm=:inductance_fluctuation_H,
        Ms=:mutual_inductance_H, Rs=:resistance_Ohm, rotor_angle=:rotor_angle, J=:inertia_kg_m2,
        lam=:damping_N_m_s_rad, id0=:initial_d_current_A, iq0=:initial_q_current_A, i00=:initial_zero_current_A,
        w0=:initial_speed_rad_s, angle0=:initial_angle_rad);
    symbol_keywords=(:winding, :zero_sequence, :flux_spec, :stator_spec, :rotor_angle))
register_network_component!("synchronous_reluctance_machine", SynchronousReluctanceMachine,
    (; winding=:winding, zero_sequence=:zero_sequence, N=:pole_pairs, stator_spec=:stator_spec,
        Ld=:d_inductance_H, Lq=:q_inductance_H, L0=:zero_inductance_H, Ls=:self_inductance_H,
        Lm=:inductance_fluctuation_H, Ms=:mutual_inductance_H, Rs=:resistance_Ohm, rotor_angle=:rotor_angle,
        J=:inertia_kg_m2, lam=:damping_N_m_s_rad, id0=:initial_d_current_A, iq0=:initial_q_current_A,
        i00=:initial_zero_current_A, w0=:initial_speed_rad_s, angle0=:initial_angle_rad);
    symbol_keywords=(:winding, :zero_sequence, :stator_spec, :rotor_angle))
register_network_component!("bldc", BLDC,
    (; emf_profile=:emf_profile, PM_max=:flux_linkage_Wb, theta_F=:flat_angle_rad, E_max=:max_emf_V,
        E_vector=:emf_table_V, dPhi_vector=:slope_table_Wb_rad, theta_vector=:table_angles_deg,
        w_meas=:measurement_speed_rad_s, N=:pole_pairs, rotor_angle=:rotor_angle, winding=:winding,
        zero_sequence=:zero_sequence, stator_spec=:stator_spec, Ld=:d_inductance_H, Lq=:q_inductance_H,
        L0=:zero_inductance_H, Ls=:self_inductance_H, Lm=:inductance_fluctuation_H, Ms=:mutual_inductance_H,
        Rs=:resistance_Ohm, J=:inertia_kg_m2, lam=:damping_N_m_s_rad, id0=:initial_d_current_A,
        iq0=:initial_q_current_A, i00=:initial_zero_current_A, w0=:initial_speed_rad_s, angle0=:initial_angle_rad);
    symbol_keywords=(:emf_profile, :rotor_angle, :winding, :zero_sequence, :stator_spec))
