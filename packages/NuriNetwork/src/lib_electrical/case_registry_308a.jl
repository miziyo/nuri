# 작업 308a 직류 브러시 전동기와 Machine Inertia를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("dc_motor", EEDCMotor,
    (; field_type=:field_type, parameterization=:parameterization, Ra=:armature_resistance_Ohm,
        La=:armature_inductance_H, constant_spec=:constant_spec, kv=:back_emf_constant_V_s_rad,
        kt=:torque_constant_N_m_A, stall_torque=:stall_torque_N_m, w_noload=:no_load_speed_rad_s,
        w_rated=:rated_speed_rad_s, P_rated=:rated_power_W, V_rated=:rated_voltage_V, damping_spec=:damping_spec,
        i_noload=:no_load_current_A, V_noload=:no_load_voltage_V, Rf=:field_resistance_Ohm, Lf=:field_inductance_H,
        Laf=:mutual_inductance_H, i_f0=:initial_field_current_A, i_a0=:initial_armature_current_A,
        J=:inertia_kg_m2, B=:damping_N_m_s_rad, w0=:initial_speed_rad_s);
    symbol_keywords=(:field_type, :parameterization, :constant_spec, :damping_spec))
register_network_component!("shunt_motor", ShuntMotor,
    (; parameterization=:parameterization, Ra=:armature_resistance_Ohm, Rf=:field_resistance_Ohm,
        Laf=:back_emf_constant_H, La=:armature_inductance_H, Lf=:field_inductance_H, w_noload=:no_load_speed_rad_s,
        w_rated=:rated_speed_rad_s, P_rated=:rated_power_W, V_rated=:rated_voltage_V,
        i_start=:starting_current_A, J=:inertia_kg_m2, B=:damping_N_m_s_rad, w0=:initial_speed_rad_s,
        i_a0=:initial_armature_current_A, i_f0=:initial_field_current_A);
    symbol_keywords=(:parameterization,))
register_network_component!("universal_motor", UniversalMotor,
    (; parameterization=:parameterization, R=:resistance_Ohm, Laf=:back_emf_constant_H, L=:inductance_H,
        w_rated=:rated_speed_rad_s, P_rated=:rated_power_W, V_rated=:rated_voltage_V, T_max=:maximum_torque_N_m,
        P_elec=:electrical_power_W, J=:inertia_kg_m2, B=:damping_N_m_s_rad, w0=:initial_speed_rad_s,
        i0=:initial_current_A);
    symbol_keywords=(:parameterization,))
register_network_component!("compound_motor", CompoundMotor,
    (; topology=:topology, polarity=:polarity, Ra=:armature_resistance_Ohm, Rs=:series_resistance_Ohm,
        Rp=:shunt_resistance_Ohm, Lsa=:series_constant_H, Lpa=:shunt_constant_H, Ls=:series_inductance_H,
        Lp=:shunt_inductance_H, k_sp=:coupling, J=:inertia_kg_m2, B=:damping_N_m_s_rad, w0=:initial_speed_rad_s,
        i_s0=:initial_series_current_A, i_p0=:initial_shunt_current_A);
    symbol_keywords=(:topology, :polarity))
register_network_component!("machine_inertia", MachineInertia,
    (; inertia_spec=:inertia_spec, S_rated=:rated_apparent_power_VA, F_rated=:rated_frequency_Hz,
        N=:pole_pairs, H=:inertia_constant_s, J=:inertia_kg_m2, damping_spec=:damping_spec, pu_D=:per_unit_damping,
        D=:damping_N_m_s_rad, initialization=:initialization, f_e0=:initial_electrical_frequency_Hz,
        f_m0=:initial_mechanical_frequency_Hz);
    symbol_keywords=(:inertia_spec, :damping_spec, :initialization))
