# 작업 311a Piezo Bender를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_PIEZO_BENDER_KEYS = (:elements, :length_m, :width_m, :thickness_m, :parameterization, :capacitance_F,
    :rated_voltage_V, :free_deflection_m, :blocking_force_N, :young_modulus_Pa, :stress_coefficient_C_m2,
    :permittivity_F_m, :inertia_parameterization, :mass_kg, :natural_frequency_Hz, :stiffness_damping_s,
    :mass_damping_1_s, :initial_voltage_V, :cantilever_constant)

register_network_component!("piezo_bender", PiezoBender, NamedTuple{EE_PIEZO_BENDER_KEYS}(EE_PIEZO_BENDER_KEYS);
    symbol_keywords=(:parameterization, :inertia_parameterization))
