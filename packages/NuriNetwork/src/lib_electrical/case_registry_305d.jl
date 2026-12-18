# 작업 305d OTA, VCO, Controlled PWM Voltage를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("ota", OTA,
    (; gm=:transconductance_S, Rin=:input_resistance_Ohm, Rout=:output_resistance_Ohm,
        Ic0=:reference_control_current_A, dynamics=:dynamics, bandwidth=:bandwidth_Hz,
        slew_rate=:current_slew_rate_A_s, I0=:initial_current_A, Vmin=:minimum_output_V, Vmax=:maximum_output_V,
        Rlim=:limit_resistance_Ohm, Icmin=:minimum_control_current_A);
    symbol_keywords=(:dynamics,))
register_network_component!("voltage_controlled_oscillator", VoltageControlledOscillator,
    (; frequency_dependence=:frequency_dependence, f_nom=:nominal_frequency_Hz, v_nom=:nominal_input_V,
        k=:frequency_gain_Hz_V, v_min=:minimum_input_V, v_max=:maximum_input_V, v_table=:input_V_table,
        f_table=:frequency_deviation_Hz_table, A=:amplitude_V, Rin=:input_resistance_Ohm, Rout=:output_resistance_Ohm,
        dynamics=:dynamics, tau=:time_constant_s, f0=:initial_frequency_Hz);
    symbol_keywords=(:frequency_dependence, :dynamics))
register_network_component!("controlled_pwm_voltage", ControlledPWMVoltage,
    (; input=:input, frequency=:frequency_Hz, delay=:delay_s, width_offset=:pulse_width_offset_s,
        min_width=:minimum_pulse_width_s, simulation_mode=:simulation_mode, V0=:input_zero_duty_V,
        V100=:input_full_duty_V, u0=:input_zero_duty, u100=:input_full_duty, amplitude=:amplitude_V);
    symbol_keywords=(:input, :simulation_mode))
