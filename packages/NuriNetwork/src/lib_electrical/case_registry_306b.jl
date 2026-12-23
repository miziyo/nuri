# 작업 306b 3상 원천, RLC·부하, 연결 블록을 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("electrical_reference", ElectricalReference, (;))
register_network_component!("open_circuit_three_phase", OpenCircuitThreePhase, (;))
register_network_component!("grounded_neutral", GroundedNeutral, (;))
register_network_component!("floating_neutral", FloatingNeutral, (; G=:parasitic_conductance_S))
register_network_component!("neutral_port", NeutralPort, (; G=:parasitic_conductance_S))
register_network_component!("delta_reference", DeltaReference, (;))
register_network_component!("phase_splitter", PhaseSplitter, (;))
register_network_component!("phase_permute", PhasePermute, (;))
register_network_component!("voltage_source_three_phase", ThreePhaseVoltageSource,
    (; V=:line_voltage_rms_V, shift=:phase_shift_rad, f=:frequency_Hz, impedance=:impedance,
        Ssc=:short_circuit_power_VA, XR=:xr_ratio, R=:resistance_Ohm, L=:inductance_H, G=:parasitic_conductance_S,
        harmonic_orders=:harmonic_orders, harmonic_ratios=:harmonic_ratios);
    symbol_keywords=(:impedance,))
register_network_component!("current_source_three_phase", ThreePhaseCurrentSource,
    (; I=:current_rms_A, shift=:phase_shift_rad, f=:frequency_Hz))
register_network_component!("controlled_source_three_phase", ControlledThreePhaseSource,
    (; quantity=:quantity, input_type=:input_type, f=:frequency_Hz, G=:parasitic_conductance_S);
    symbol_keywords=(:quantity, :input_type))
register_network_component!("rlc_three_phase", RLCThreePhase,
    (; structure=:structure, R=:resistance_Ohm, L=:inductance_H, C=:capacitance_F,
        r_C=:capacitor_series_resistance_Ohm, g_L=:inductor_parallel_conductance_S,
        r_C_bundle=:bundle_series_resistance);
    symbol_keywords=(:structure,))
register_network_component!("three_phase_load", ThreePhaseLoad,
    (; connection=:connection, parameterization=:parameterization, structure=:structure, V=:rated_voltage_V,
        P=:real_power_W, f=:frequency_Hz, QL=:inductive_power_var, QC=:capacitive_power_var, R=:resistance_Ohm,
        L=:inductance_H, C=:capacitance_F, r_C=:capacitor_series_resistance_Ohm,
        g_L=:inductor_parallel_conductance_S, r_C_bundle=:bundle_series_resistance);
    symbol_keywords=(:connection, :parameterization, :structure))
