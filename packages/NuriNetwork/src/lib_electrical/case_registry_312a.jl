# 작업 312a 과도·차과도 리액턴스 동기 기계를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_MODEL21_KEYS = (:rated_power_VA, :rated_voltage_V, :frequency_Hz, :pole_pairs, :parameterization,
    :field_current_A, :Ladu, :Laqu, :Ll, :Ra, :Lfd, :Rfd, :L1d, :R1d, :L1q, :R1q, :Xd, :Xq, :Xd1, :Xd2, :Xq2, :Td01,
    :Td02, :Tq02, :initial_angle_rad, :initial_voltages_pu, :exact_time_constants)

register_network_component!("synchronous_machine_model_2_1", SynchronousMachineModel21,
    NamedTuple{EE_MODEL21_KEYS}(EE_MODEL21_KEYS); symbol_keywords=(:parameterization,))

const EE_GENTPJ_KEYS = (:rated_power_VA, :rated_voltage_V, :frequency_Hz, :pole_pairs, :Ra, :Xl, :Xd, :Xq, :Xd1,
    :Xq1, :Xd2, :Xq2, :Td01, :Td02, :Tq01, :Tq02, :initial_angle_rad, :initial_voltages_pu)

register_network_component!("synchronous_machine_gentpj", SynchronousMachineGENTPJ,
    NamedTuple{EE_GENTPJ_KEYS}(EE_GENTPJ_KEYS))
