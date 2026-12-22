# 작업 310z Piezo Stack을 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_PIEZO_STACK_KEYS = (:parameterization, :area_m2, :free_displacement_m, :blocking_force_N, :test_voltage_V,
    :capacitance_F, :layer_thickness_m, :layers, :charge_constant_m_V, :permittivity_F_m, :compliance_m2_N,
    :resonant_frequency_Hz, :quality_factor, :damping_N_s_m, :effective_mass_kg, :initial_voltage_V,
    :initial_displacement_m)

register_network_component!("piezo_stack", PiezoStack, NamedTuple{EE_PIEZO_STACK_KEYS}(EE_PIEZO_STACK_KEYS);
    symbol_keywords=(:parameterization,))
