# 작업 312i Synchronous Machine (Six-Phase)를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_SIX_PHASE_KEYS = (:rated_power_VA, :rated_voltage_V, :frequency_Hz, :pole_pairs, :zero_sequence,
    :rotor_angle, :Rs, :Ll, :Lmd, :Lmq, :Rfd, :Llfd, :Rkd, :Llkd, :Rkq, :Llkq, :initial_rotor_angle_rad,
    :initial_fluxes_pu)

register_network_component!("synchronous_machine_six_phase", SynchronousMachineSixPhase,
    NamedTuple{EE_SIX_PHASE_KEYS}(EE_SIX_PHASE_KEYS); symbol_keywords=(:zero_sequence, :rotor_angle))
