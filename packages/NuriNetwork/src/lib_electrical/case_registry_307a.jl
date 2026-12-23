# 작업 307a Crystal, Supercapacitor, Diffusion Resistor를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("crystal", Crystal,
    (; parameterization=:parameterization, fs=:series_frequency_Hz, fa=:parallel_frequency_Hz,
        L1=:motional_inductance_H, R1_spec=:resistance_parameterization, Q=:quality_factor, R1=:series_resistance_Ohm,
        C1=:motional_capacitance_F, CL=:load_capacitance_F, C0=:shunt_capacitance_F, v0=:initial_voltage_V);
    symbol_keywords=(:parameterization, :resistance_parameterization))
register_network_component!("supercapacitor", Supercapacitor,
    (; R=:resistances_Ohm, C=:capacitances_F, Kv=:voltage_gain_F_V, R_discharge=:self_discharge_resistance_Ohm,
        Nseries=:series_cells, Nparallel=:parallel_cells, v0=:initial_voltage_V,
        discharge_across_string=:discharge_across_string))
register_network_component!("diffusion_resistor", DiffusionResistor,
    (; R=:resistance_Ohm, tolerance=:tolerance_percent, tolerance_application=:tolerance_application,
        parameterization=:parameterization, vcrit=:critical_voltage_V, vco=:corner_voltage_V,
        p2=:quadratic_coefficient, theta2=:quadratic_inverse_V, p3=:linear_coefficient, theta3=:linear_inverse_V);
    symbol_keywords=(:tolerance_application, :parameterization))
