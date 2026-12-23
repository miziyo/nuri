# 작업 302b Solar Cell과 Battery를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("solar_cell", SolarCell,
    (; parameterization=:parameterization, Isc=:short_circuit_current_A, Voc=:open_circuit_voltage_V,
        Is=:saturation_current_A, Is2=:second_saturation_current_A, Iph0=:photo_current_A,
        Ir0=:reference_irradiance_W_m2, N=:emission_coefficient, N2=:second_emission_coefficient,
        Rs=:series_resistance_Ohm, Rp=:parallel_resistance_Ohm, series_cells=:series_cells,
        parallel_strings=:parallel_strings, TIPH1=:TIPH1, EG=:EG, TXIS1=:TXIS1, TXIS2=:TXIS2, TRS1=:TRS1,
        TRP1=:TRP1, Tm=:measurement_temperature_K, Ts=:simulation_temperature_K);
    symbol_keywords=(:parameterization,))
register_network_component!("battery_electrical", EEBattery,
    (; capacity=:capacity, Vnom=:nominal_voltage_V, R0=:internal_resistance_Ohm, directional=:directional,
        R_charge=:charge_resistance_Ohm, R_discharge=:discharge_resistance_Ohm, AH=:capacity_Ah, V1=:voltage_V1,
        AH1=:charge_AH1, self_discharge=:self_discharge, R_self=:self_discharge_resistance_Ohm,
        R_rc=:rc_resistances_Ohm, tau_rc=:rc_time_constants_s, expose_charge=:expose_charge,
        AH0=:initial_charge_Ah, v_rc0=:initial_rc_voltages_V, self_discharge_location=:self_discharge_location);
    symbol_keywords=(:capacity, :self_discharge_location))
