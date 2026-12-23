# 작업 310s Machine Mechanical Power를 케이스 파일 (CLI) 부품 type으로 등록한다.

const EE_MACHINE_MECHANICAL_POWER_CASE_KEYS = (; convention=:convention, rated_power_VA=:rated_power_VA,
    rated_frequency_Hz=:rated_frequency_Hz, pole_pairs=:pole_pairs, input_unit=:input_unit,
    peak_torque_ratio=:peak_torque_ratio, inertia=:inertia, inertia_constant_s=:inertia_constant_s,
    inertia_kg_m2=:inertia_kg_m2, damping=:damping, damping_pu=:damping_pu, damping_N_m_s_rad=:damping_N_m_s_rad,
    initialization=:initialization, initial_electrical_frequency_Hz=:initial_electrical_frequency_Hz,
    initial_mechanical_frequency_Hz=:initial_mechanical_frequency_Hz, block_negative_power=:block_negative_power)

register_network_component!("machine_mechanical_power", MachineMechanicalPower,
    EE_MACHINE_MECHANICAL_POWER_CASE_KEYS;
    symbol_keywords=(:convention, :input_unit, :inertia, :damping, :initialization))
