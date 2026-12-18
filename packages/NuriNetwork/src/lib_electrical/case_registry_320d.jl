# 작업 320d Fuel Cell Equivalent Circuit을 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("fuel_cell_equivalent_circuit", FuelCellEquivalentCircuit,
    (; open_circuit_voltage=:open_circuit_voltage_V, tafel_slope=:tafel_slope_V,
        exchange_current=:exchange_current_A, active_area=:area_cm2, membrane_thickness=:membrane_thickness_mm,
        membrane_slices=:slices, dry_density=:density_g_cm3, molecular_mass=:molar_mass_g_mol,
        overpotential_resistance=:rc_resistance_Ohm, overpotential_time_constant=:time_constant_s,
        cell_temperature=:temperature_K, temperature_input=:temperature_input, moisture_option=:moisture_mode,
        moisture_inputs=:moisture_inputs, anode_humidity=:anode_humidity, cathode_humidity=:cathode_humidity,
        anode_lambda=:anode_lambda, cathode_lambda=:cathode_lambda, initial_humidity=:initial_humidity,
        initial_lambda=:initial_lambda, diffusion_option=:diffusion_mode, diffusion_coefficient=:diffusion_m2_s,
        drag_option=:drag_mode, drag_coefficient=:drag_coefficient, drag_scale=:drag_scale);
    symbol_keywords=(:moisture_mode, :diffusion_mode, :drag_mode))
