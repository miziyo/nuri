# 작업 313c: FEM 표 기계 (FEM-Parameterized PMSM, Synchronous Machine, Induction Machine) 케이스 파일 등록.
# 표는 중첩 배열 (바깥 번호가 첫 축)로 준다.

register_network_component!("fem_parameterized_pmsm", FEMParameterizedPMSM,
    (; parameterization=:parameterization, winding=:winding, pole_pairs=:pole_pairs, park_rule=:park_rule,
        interpolation=:interpolation, resistance_Ohm=:resistance_Ohm, mutual_inductance_H=:mutual_inductance_H,
        zero_inductance_H=:zero_inductance_H, currents_A=:currents_A, angles_deg=:angles_deg,
        flux_current_slope_table_H=:flux_current_slope_table_H,
        flux_angle_slope_table_Wb_rad=:flux_angle_slope_table_Wb_rad, calculate_torque=:calculate_torque,
        torque_table_N_m=:torque_table_N_m, d_currents_A=:d_currents_A, q_currents_A=:q_currents_A,
        d_inductance_table_H=:d_inductance_table_H, q_inductance_table_H=:q_inductance_table_H,
        pm_flux_table_Wb=:pm_flux_table_Wb, a_currents_A=:a_currents_A, b_currents_A=:b_currents_A,
        c_currents_A=:c_currents_A, a_slope_table_H=:a_slope_table_H, b_slope_table_H=:b_slope_table_H,
        c_slope_table_H=:c_slope_table_H, angle_slope_table_Wb_rad=:angle_slope_table_Wb_rad,
        current_magnitudes_A=:current_magnitudes_A, current_advances_deg=:current_advances_deg,
        d_flux_table_Wb=:d_flux_table_Wb, q_flux_table_Wb=:q_flux_table_Wb, a_flux_table_Wb=:a_flux_table_Wb,
        iron_loss=:iron_loss, reference_frequency_Hz=:reference_frequency_Hz,
        short_circuit_current_A=:short_circuit_current_A, open_circuit_losses_W=:open_circuit_losses_W,
        short_circuit_losses_W=:short_circuit_losses_W, loss_coefficient_tables=:loss_coefficient_tables,
        loss_speeds_rad_s=:loss_speeds_rad_s, rotor_loss_table_W=:rotor_loss_table_W,
        stator_loss_table_W=:stator_loss_table_W, inertia_kg_m2=:inertia_kg_m2,
        damping_N_m_s_rad=:damping_N_m_s_rad, initial_currents_A=:initial_currents_A,
        initial_speed_rad_s=:initial_speed_rad_s, initial_angle_rad=:initial_angle_rad, instrumented=:instrumented);
    symbol_keywords=(:parameterization, :winding, :park_rule, :interpolation, :iron_loss))

register_network_component!("fem_parameterized_synchronous_machine", FEMParameterizedSynchronousMachine,
    (; winding=:winding, pole_pairs=:pole_pairs, park_rule=:park_rule, interpolation=:interpolation,
        resistance_Ohm=:resistance_Ohm, field_resistance_Ohm=:field_resistance_Ohm,
        zero_inductance_H=:zero_inductance_H, current_magnitudes_A=:current_magnitudes_A,
        current_advances_deg=:current_advances_deg, field_currents_A=:field_currents_A, angles_deg=:angles_deg,
        a_flux_table_Wb=:a_flux_table_Wb, torque_table_N_m=:torque_table_N_m, iron_loss=:iron_loss,
        loss_coefficient_tables=:loss_coefficient_tables, inertia_kg_m2=:inertia_kg_m2,
        damping_N_m_s_rad=:damping_N_m_s_rad, initial_currents_A=:initial_currents_A,
        initial_field_current_A=:initial_field_current_A, initial_speed_rad_s=:initial_speed_rad_s,
        initial_angle_rad=:initial_angle_rad, instrumented=:instrumented);
    symbol_keywords=(:winding, :park_rule, :interpolation, :iron_loss))

const EE_FEM_INDUCTION_CASE_KEYS = (; pole_pairs=:pole_pairs, interpolation=:interpolation,
    stator_resistance_Ohm=:stator_resistance_Ohm, rotor_resistance_Ohm=:rotor_resistance_Ohm,
    d_currents_A=:d_currents_A, q_currents_A=:q_currents_A, d_flux_table_Wb=:d_flux_table_Wb,
    q_flux_table_Wb=:q_flux_table_Wb, rotor_resistance_frequencies_Hz=:rotor_resistance_frequencies_Hz,
    rotor_resistance_table_Ohm=:rotor_resistance_table_Ohm, inertia_kg_m2=:inertia_kg_m2,
    damping_N_m_s_rad=:damping_N_m_s_rad, initial_currents_A=:initial_currents_A,
    initial_flux_angle_rad=:initial_flux_angle_rad, initial_speed_rad_s=:initial_speed_rad_s,
    initial_angle_rad=:initial_angle_rad, instrumented=:instrumented)

register_network_component!("fem_parameterized_induction_machine_squirrel_cage",
    FEMParameterizedInductionMachineSquirrelCage, EE_FEM_INDUCTION_CASE_KEYS; symbol_keywords=(:interpolation,))
register_network_component!("fem_parameterized_induction_machine_wound_rotor", FEMParameterizedInductionMachineWoundRotor,
    EE_FEM_INDUCTION_CASE_KEYS; symbol_keywords=(:interpolation,))
