# 작업 312q 블록의 케이스 파일 등록.

register_network_component!("regulated_dc_dc_converter", RegulatedDCDCConverter,
    (; voltage_reference=:voltage_reference, output_voltage_V=:output_voltage_V, rated_power_W=:rated_power_W,
        droop=:droop, droop_parameterization=:droop_parameterization, droop_V_A=:droop_V_A,
        droop_percent=:droop_percent, droop_reference_V=:droop_reference_V, bidirectional=:bidirectional,
        off_conductance_S=:off_conductance_S, zero_power_loss_W=:zero_power_loss_W, losses=:losses,
        efficiency_percent=:efficiency_percent, table_variables=:table_variables, table_currents_A=:table_currents_A,
        table_voltages_V=:table_voltages_V, table_temperatures_K=:table_temperatures_K,
        efficiency_table_percent=:efficiency_table_percent, dynamics=:dynamics, time_constant_s=:time_constant_s,
        initial_voltage_V=:initial_voltage_V, minimum_supply_V=:minimum_supply_V,
        input_off_resistance_Ohm=:input_off_resistance_Ohm, output_off_resistance_Ohm=:output_off_resistance_Ohm,
        thermal=:thermal, thermal_mass_J_K=:thermal_mass_J_K, initial_temperature_K=:initial_temperature_K);
    symbol_keywords=(:voltage_reference, :droop_parameterization, :losses, :table_variables))

register_network_component!("thyristor", Thyristor,
    (; model=:model, on_voltage_V=:on_voltage_V, on_current_A=:on_current_A, off_current_A=:off_current_A,
        off_voltage_V=:off_voltage_V, gate_trigger_current_A=:gate_trigger_current_A,
        gate_trigger_voltage_V=:gate_trigger_voltage_V, test_voltage_V=:test_voltage_V,
        test_resistance_Ohm=:test_resistance_Ohm, critical_dvdt_V_s=:critical_dvdt_V_s,
        test_gate_resistance_Ohm=:test_gate_resistance_Ohm, npn_transit=:npn_transit, turn_on_time_s=:turn_on_time_s,
        turn_on_gate_current_A=:turn_on_gate_current_A, npn_transit_time_s=:npn_transit_time_s,
        pnp_transit=:pnp_transit, pnp_transit_time_s=:pnp_transit_time_s, shunt_resistance_Ohm=:shunt_resistance_Ohm,
        gate_resistance_Ohm=:gate_resistance_Ohm, gain_product=:gain_product,
        measurement_temperature_K=:measurement_temperature_K, on_voltages_V=:on_voltages_V,
        on_currents_A=:on_currents_A, holding_current_A=:holding_current_A, delay_time_s=:delay_time_s,
        delay_gate_current_A=:delay_gate_current_A, rise_time_s=:rise_time_s,
        on_resistance_Ohm=:on_resistance_Ohm);
    symbol_keywords=(:model, :npn_transit, :pnp_transit))
