# 작업 312p 블록의 케이스 파일 등록.

register_network_component!("fuel_cell", FuelCell,
    (; fidelity=:fidelity, open_circuit_voltage_V=:open_circuit_voltage_V, tafel_slope_V=:tafel_slope_V,
        internal_resistance_Ohm=:internal_resistance_Ohm, exchange_current_A=:exchange_current_A,
        collapse_current_A=:collapse_current_A, cells=:cells, stacks=:stacks,
        nominal_hydrogen_pressure_Pa=:nominal_hydrogen_pressure_Pa, nominal_oxygen_pressure_Pa=:nominal_oxygen_pressure_Pa,
        hydrogen_fraction=:hydrogen_fraction, oxygen_fraction=:oxygen_fraction, vapor_fraction=:vapor_fraction,
        activation_delay=:activation_delay, dynamic_resistance_Ohm=:dynamic_resistance_Ohm,
        time_constant_s=:time_constant_s, nominal_temperature_K=:nominal_temperature_K,
        thermal_mass_J_K=:thermal_mass_J_K, initial_temperature_K=:initial_temperature_K);
    symbol_keywords=(:fidelity,))

register_network_component!("electrolyzer", Electrolyzer,
    (; ph_model=:ph_model, resistance_Ohm=:resistance_Ohm, area_m2=:area_m2, distance_m=:distance_m, cells=:cells,
        initial_ph=:initial_ph, constant_ph=:constant_ph, ph_vector=:ph_vector,
        resistivity_MOhm_cm=:resistivity_MOhm_cm, efficiency_temperature_K=:efficiency_temperature_K,
        efficiency=:efficiency);
    symbol_keywords=(:ph_model,))
