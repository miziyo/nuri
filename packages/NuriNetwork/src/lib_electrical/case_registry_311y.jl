# 작업 311y 계자 권선 동기 기계를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_ROUND_ROTOR_KEYS = (:rated_power_VA, :rated_voltage_V, :frequency_Hz, :pole_pairs, :field_current_A,
    :zero_sequence, :Ladu, :Laqu, :L0, :Ll, :Ra, :Lfd, :Rfd, :L1d, :R1d, :L1q, :R1q, :L2q, :R2q,
    :initial_rotor_angle_rad, :initial_fluxes_pu)

register_network_component!("synchronous_machine_round_rotor", SynchronousMachineRoundRotor,
    NamedTuple{EE_ROUND_ROTOR_KEYS}(EE_ROUND_ROTOR_KEYS); symbol_keywords=(:zero_sequence,))

const EE_SALIENT_POLE_KEYS = (:rated_power_VA, :rated_voltage_V, :frequency_Hz, :pole_pairs, :field_current_A,
    :zero_sequence, :Ladu, :Laqu, :L0, :Ll, :Ra, :Lfd, :Rfd, :L1d, :R1d, :L1q, :R1q, :initial_rotor_angle_rad,
    :initial_fluxes_pu)

register_network_component!("synchronous_machine_salient_pole", SynchronousMachineSalientPole,
    NamedTuple{EE_SALIENT_POLE_KEYS}(EE_SALIENT_POLE_KEYS); symbol_keywords=(:zero_sequence,))

const EE_MODEL1_KEYS = (:zero_sequence, :pole_pairs, :stator_spec, :d_inductance_H, :q_inductance_H,
    :zero_inductance_H, :self_inductance_H, :inductance_fluctuation_H, :mutual_inductance_H, :field_inductance_H,
    :field_mutual_inductance_H, :resistance_Ohm, :field_resistance_Ohm, :rotor_angle, :inertia_kg_m2,
    :damping_N_m_s_rad, :initial_d_current_A, :initial_q_current_A, :initial_zero_current_A,
    :initial_field_current_A, :initial_speed_rad_s, :initial_angle_rad)

register_network_component!("synchronous_machine_model_1", SynchronousMachineModel1,
    NamedTuple{EE_MODEL1_KEYS}(EE_MODEL1_KEYS); symbol_keywords=(:zero_sequence, :stator_spec, :rotor_angle))

const EE_SIMPLIFIED_SM_KEYS = (:rated_power_VA, :rated_voltage_V, :frequency_Hz, :pole_pairs, :parameterization,
    :resistance_Ohm, :inductance_H, :resistance_pu, :inductance_pu, :initial_currents_A, :initial_angle_rad)

register_network_component!("simplified_synchronous_machine", SimplifiedSynchronousMachine,
    NamedTuple{EE_SIMPLIFIED_SM_KEYS}(EE_SIMPLIFIED_SM_KEYS); symbol_keywords=(:parameterization,))
