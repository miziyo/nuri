# 작업 312k 블록의 케이스 파일 등록.

register_network_component!("simplified_induction_motor", SimplifiedInductionMotor,
    (; parameterization=:parameterization, rated_power_W=:rated_power_W, rated_speed_rpm=:rated_speed_rpm,
        rated_voltage_V=:rated_voltage_V, rated_frequency_Hz=:rated_frequency_Hz, rated_current_A=:rated_current_A,
        resistance_source=:resistance_source, efficiency_percent=:efficiency_percent, power_factor=:power_factor,
        measured_stator_resistance_Ohm=:measured_stator_resistance_Ohm, pole_pairs=:pole_pairs, phases=:phases,
        connection=:connection, supply_voltage_V=:supply_voltage_V, supply_frequency_Hz=:supply_frequency_Hz,
        R1=:stator_resistance_Ohm, R2=:rotor_resistance_Ohm, L1=:stator_inductance_H, L2=:rotor_inductance_H,
        Lm=:magnetizing_inductance_H, J=:inertia_kg_m2, B=:damping_N_m_s_rad, initial_speed_rpm=:initial_speed_rpm);
    symbol_keywords=(:parameterization, :resistance_source, :connection))
register_network_component!("synchronous_machine_field_circuit", SynchronousMachineFieldCircuit,
    (; unit=:unit, rated_power_VA=:rated_power_VA, base_source=:base_source, field_current_A=:field_current_A,
        field_voltage_V=:field_voltage_V, Ladu=:mutual_inductance_pu, Rfd=:field_resistance_pu);
    symbol_keywords=(:unit, :base_source))
register_network_component!("machine_measurement", MachineMeasurement,
    (; machine=:machine, output=:output, rated_power_VA=:rated_power_VA, rated_voltage_V=:rated_voltage_V,
        frequency_Hz=:frequency_Hz, pole_pairs=:pole_pairs, field_voltage_base_V=:field_voltage_base_V,
        field_current_base_A=:field_current_base_A);
    symbol_keywords=(:machine,))
