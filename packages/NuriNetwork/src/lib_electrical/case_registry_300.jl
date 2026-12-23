# 작업 300 블록을 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 Simscape 매개변수 이름을 따른다.

register_network_component!("variable_capacitor", VariableCapacitor,
    (Cmin=:minimum_capacitance_F, r=:series_resistance_Ohm, g=:parallel_conductance_S, Q0=:initial_charge_C))
register_network_component!("variable_inductor", VariableInductor,
    (Lmin=:minimum_inductance_H, r=:series_resistance_Ohm, g=:parallel_conductance_S, phi0=:initial_flux_Wb))
register_network_component!("potentiometer", Potentiometer, (R=:resistance_Ohm, Rmin=:minimum_resistance_Ohm,
    additive_minimum=:additive_minimum))
register_network_component!("constant_current_load", ConstantCurrentLoad, (I=:current_A, Vmin=:minimum_voltage_V,
    reverse_blocking=:reverse_blocking, G_reverse=:reverse_conductance_S))
register_network_component!("constant_power_load", ConstantPowerLoad, (P=:power_W, Vmin=:minimum_voltage_V,
    reverse_blocking=:reverse_blocking, G_reverse=:reverse_conductance_S))
register_network_component!("varistor", Varistor,
    (model=:model, Vc=:clamping_voltage_V, Roff=:off_resistance_Ohm, Ron=:on_resistance_Ohm,
        Iref=:reference_current_A, Vref=:reference_voltage_V, alpha=:exponent);
    symbol_keywords=(:model,))
register_network_component!("incandescent_lamp", IncandescentLamp,
    (R0=:cold_resistance_Ohm, Vr=:rated_voltage_V, Ir=:rated_current_A, alpha=:temperature_coefficient_1_K,
        T0=:ambient_temperature_K, tau=:time_constant_s, T_init=:initial_temperature_K))
