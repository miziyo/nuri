# 작업 310o 다상·선형·dq0·단상 PMSM을 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("pmsm_five_phase", PMSMFivePhase,
    (; winding=:winding, zero_sequence=:zero_sequence, N=:pole_pairs, flux_spec=:flux_spec, PM=:flux_linkage_Wb,
        kt=:torque_constant_N_m_A, ke=:back_emf_constant_V_s_rad, stator_spec=:stator_spec, Ld=:d_inductance_H,
        Lq=:q_inductance_H, L0=:zero_inductance_H, Ls=:self_inductance_H, Lm=:inductance_fluctuation_H,
        Ms=:mutual_inductance_H, Rs=:resistance_Ohm, rotor_angle=:rotor_angle, J=:inertia_kg_m2,
        lam=:damping_N_m_s_rad, i0=:initial_currents_A, w0=:initial_speed_rad_s, angle0=:initial_angle_rad);
    symbol_keywords=(:winding, :zero_sequence, :flux_spec, :stator_spec, :rotor_angle))
register_network_component!("pmsm_four_phase", PMSMFourPhase,
    (; winding=:winding, zero_sequence=:zero_sequence, N=:pole_pairs, flux_spec=:flux_spec, PM=:flux_linkage_Wb,
        kt=:torque_constant_N_m_A, ke=:back_emf_constant_V_s_rad, stator_spec=:stator_spec, Ld=:d_inductance_H,
        Lq=:q_inductance_H, L0=:zero_inductance_H, Ls=:self_inductance_H, Lm=:inductance_fluctuation_H,
        Ms=:mutual_inductance_H, Rs=:resistance_Ohm, rotor_angle=:rotor_angle, J=:inertia_kg_m2,
        lam=:damping_N_m_s_rad, i0=:initial_currents_A, w0=:initial_speed_rad_s, angle0=:initial_angle_rad);
    symbol_keywords=(:winding, :zero_sequence, :flux_spec, :stator_spec, :rotor_angle))
register_network_component!("pmsm_six_phase", PMSMSixPhase,
    (; zero_sequence=:zero_sequence, N=:pole_pairs, flux_spec=:flux_spec, PM=:flux_linkage_Wb,
        kt=:torque_constant_N_m_A, ke=:back_emf_constant_V_s_rad, stator_spec=:stator_spec, Ld=:d_inductance_H,
        Lq=:q_inductance_H, L0=:zero_inductance_H, Ls=:self_inductance_H, Lm=:inductance_fluctuation_H,
        Ms=:mutual_inductance_H, Rs=:resistance_Ohm, rotor_angle=:rotor_angle, J=:inertia_kg_m2,
        lam=:damping_N_m_s_rad, i0=:initial_currents_A, w0=:initial_speed_rad_s, angle0=:initial_angle_rad);
    symbol_keywords=(:zero_sequence, :flux_spec, :stator_spec, :rotor_angle))
register_network_component!("pmlsm", PMLSM,
    (; winding=:winding, zero_sequence=:zero_sequence, tau=:pole_pitch_m, flux_spec=:flux_spec,
        PM=:flux_linkage_Wb, kf=:force_constant_N_A, ke=:back_emf_constant_V_s_m, stator_spec=:stator_spec,
        Ld=:d_inductance_H, Lq=:q_inductance_H, L0=:zero_inductance_H, Ls=:self_inductance_H,
        Lm=:inductance_fluctuation_H, Ms=:mutual_inductance_H, Rs=:resistance_Ohm, rotor_angle=:rotor_angle,
        M=:mass_kg, lam=:damping_N_s_m, id0=:initial_d_current_A, iq0=:initial_q_current_A,
        i00=:initial_zero_current_A, v0=:initial_velocity_m_s, x0=:initial_position_m);
    symbol_keywords=(:winding, :zero_sequence, :flux_spec, :stator_spec, :rotor_angle))
register_network_component!("pmsm_dq0", PMSMDQ0,
    (; zero_sequence=:zero_sequence, N=:pole_pairs, flux_spec=:flux_spec, PM=:flux_linkage_Wb,
        kt=:torque_constant_N_m_A, ke=:back_emf_constant_V_s_rad, stator_spec=:stator_spec, Ld=:d_inductance_H,
        Lq=:q_inductance_H, L0=:zero_inductance_H, Ls=:self_inductance_H, Lm=:inductance_fluctuation_H,
        Ms=:mutual_inductance_H, Rs=:resistance_Ohm, J=:inertia_kg_m2, lam=:damping_N_m_s_rad,
        id0=:initial_d_current_A, iq0=:initial_q_current_A, i00=:initial_zero_current_A, w0=:initial_speed_rad_s);
    symbol_keywords=(:zero_sequence, :flux_spec, :stator_spec))
register_network_component!("pmsm_single_phase", PMSMSinglePhase,
    (; N=:pole_pairs, flux_spec=:flux_spec, PM=:flux_linkage_Wb, ke=:back_emf_constant_V_s_rad, L=:inductance_H,
        R=:resistance_Ohm, theta_s=:standstill_angle_deg, J=:inertia_kg_m2, lam=:damping_N_m_s_rad,
        i0=:initial_current_A, w0=:initial_speed_rad_s, angle0=:initial_angle_rad,
        mechanical_standstill_angle=:mechanical_standstill_angle);
    symbol_keywords=(:flux_spec,))
