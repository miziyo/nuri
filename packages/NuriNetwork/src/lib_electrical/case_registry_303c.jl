# 작업 303c 광전 소자와 Pressure Transducer를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("light_emitting_diode", LightEmittingDiode,
    (; parameterization=:parameterization, I=:currents_A, V=:voltages_V, IS=:saturation_current_A,
        N=:emission_coefficient, RS=:series_resistance_Ohm, Tm=:measurement_temperature_K,
        optical_power_per_current=:optical_power_W_A, iv_points_at_terminals=:iv_points_at_terminals);
    symbol_keywords=(:parameterization,))
register_network_component!("photodiode", Photodiode,
    (; sensitivity_parameterization=:sensitivity_parameterization, measured_current=:measured_current_A,
        flux_density=:flux_density_W_m2, sensitivity=:sensitivity_m2_A_W,
        diode_parameterization=:diode_parameterization, I1=:forward_current_A, V1=:forward_voltage_V,
        IS=:dark_current_A, N=:emission_coefficient, RS=:series_resistance_Ohm, Tm=:measurement_temperature_K,
        iv_points_at_terminals=:iv_points_at_terminals);
    symbol_keywords=(:sensitivity_parameterization, :diode_parameterization))
register_network_component!("pressure_transducer", PressureTransducer,
    (; fluid=:fluid, pressure_range=:pressure_range_Pa, operation_mode=:operation_mode,
        reference_pressure=:reference_pressure_Pa, atmospheric_pressure=:atmospheric_pressure_Pa,
        full_scale=:full_scale_V, R_out=:output_resistance_Ohm, dynamics=:dynamics, bandwidth=:bandwidth_Hz,
        initial_pressure=:initial_pressure_Pa, clamp_before_filter=:clamp_before_filter);
    symbol_keywords=(:fluid, :operation_mode))
