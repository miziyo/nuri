# 작업 320a Battery Equivalent Circuit (batt_lib)을 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("battery_equivalent_circuit", BatteryEquivalentCircuit,
    (; ThermalModel=:thermal_model, RCPairs=:rc_pairs, CurrentDependence=:current_dependence,
        SelfDischarge=:self_discharge, Hysteresis=:hysteresis, EntropicHeat=:entropic_heat,
        ExposeMeasurements=:expose_measurements,
        ExtrapolationMethod=:extrapolation, SOCBreakpoints=:soc_points, TemperatureBreakpoints=:temperature_points_K,
        ResistanceSOCBreakpoints=:resistance_soc_points,
        ResistanceTemperatureBreakpoints=:resistance_temperature_points_K,
        ResistanceCurrentBreakpoints=:resistance_current_points_A, BatteryCapacity=:capacity_Ah,
        OpenCircuitVoltage=:open_circuit_voltage_V, R0=:series_resistance_Ohm,
        ChargeR0=:charge_series_resistance_Ohm, DischargeR0=:discharge_series_resistance_Ohm,
        R=:rc_resistances_Ohm, Tau=:rc_time_constants_s, ChargeR=:charge_rc_resistances_Ohm,
        ChargeTau=:charge_rc_time_constants_s, DischargeR=:discharge_rc_resistances_Ohm,
        DischargeTau=:discharge_rc_time_constants_s, SelfDischargeR=:self_discharge_resistance_Ohm,
        HysteresisMaxVoltage=:hysteresis_max_V, HysteresisInstVoltage=:hysteresis_instant_V,
        HysteresisRate=:hysteresis_rate, EntropicCoefficient=:entropic_coefficient_V_K,
        SimulationTemperature=:simulation_temperature_K, BatteryThermalMass=:thermal_mass_J_K, SOC0=:initial_soc,
        V_rc0=:initial_rc_voltages_V, h0=:initial_hysteresis, T0=:initial_temperature_K);
    symbol_keywords=(:thermal_model, :current_dependence, :extrapolation))
