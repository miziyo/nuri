# 작업 312b Induction Machine (Single-Phase)를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_SINGLE_PHASE_INDUCTION_KEYS = (:winding_type, :frequency_Hz, :pole_pairs, :main_resistance_Ohm, :main_leakage_H,
    :rotor_resistance_Ohm, :rotor_leakage_H, :magnetizing_H, :auxiliary_resistance_Ohm, :auxiliary_leakage_H,
    :turns_ratio, :start_resistance_Ohm, :start_capacitance_F, :run_resistance_Ohm, :run_capacitance_F,
    :switching_speed_fraction, :inertia_kg_m2, :damping_N_m_s_rad, :initial_speed_rad_s, :zero_crossing_switch)

register_network_component!("induction_machine_single_phase", InductionMachineSinglePhase,
    NamedTuple{EE_SINGLE_PHASE_INDUCTION_KEYS}(EE_SINGLE_PHASE_INDUCTION_KEYS); symbol_keywords=(:winding_type,))
