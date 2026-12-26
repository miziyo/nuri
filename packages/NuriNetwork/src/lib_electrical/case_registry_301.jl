# 작업 301 원천을 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 SPICE 매개변수 이름을 따른다.

const EE_PULSE_KEYS_V = (V1=:initial_V, V2=:pulsed_V, TD=:delay_s, TR=:rise_s, TF=:fall_s, PW=:width_s, PER=:period_s)
const EE_PULSE_KEYS_A = (I1=:initial_A, I2=:pulsed_A, TD=:delay_s, TR=:rise_s, TF=:fall_s, PW=:width_s, PER=:period_s,
    Gmin_param=:minimum_conductance)

register_network_component!("ee_voltage_source", ElectricalVoltageSource,
    (dc_voltage=:dc_voltage_V, ac_voltage=:amplitude_V, ac_frequency=:frequency_Hz, ac_shift=:phase_deg))
register_network_component!("ee_current_source", ElectricalCurrentSource,
    (dc_current=:dc_current_A, ac_current=:amplitude_A, ac_frequency=:frequency_Hz, ac_shift=:phase_deg))
register_network_component!("positive_supply_rail", PositiveSupplyRail, (V=:voltage_V,))
register_network_component!("negative_supply_rail", NegativeSupplyRail, (V=:voltage_V,))
register_network_component!("pulse_voltage_source", PulseVoltageSource, EE_PULSE_KEYS_V)
register_network_component!("pulse_current_source", PulseCurrentSource, EE_PULSE_KEYS_A)
register_network_component!("piecewise_linear_voltage_source", PiecewiseLinearVoltageSource,
    (t=:times_s, v=:voltages_V, repeat=:repeat, linear_extrapolation=:linear_extrapolation))
register_network_component!("piecewise_linear_current_source", PiecewiseLinearCurrentSource,
    (t=:times_s, i=:currents_A, repeat=:repeat, linear_extrapolation=:linear_extrapolation,
        Gmin_param=:minimum_conductance))
register_network_component!("sine_voltage_source", SineVoltageSource,
    (VO=:offset_V, VA=:amplitude_V, FREQ=:frequency_Hz, PHASE=:phase_rad, TD=:delay_s, THETA=:damping_1_s))
register_network_component!("sine_current_source", SineCurrentSource,
    (IO=:offset_A, IA=:amplitude_A, FREQ=:frequency_Hz, PHASE=:phase_rad, TD=:delay_s, THETA=:damping_1_s,
        Gmin_param=:minimum_conductance))
register_network_component!("exponential_voltage_source", ExponentialVoltageSource,
    (V1=:initial_V, V2=:pulsed_V, TD1=:rise_delay_s, TAU1=:rise_time_constant_s, TD2=:fall_delay_s,
        TAU2=:fall_time_constant_s))
register_network_component!("exponential_current_source", ExponentialCurrentSource,
    (I1=:initial_A, I2=:pulsed_A, TD1=:rise_delay_s, TAU1=:rise_time_constant_s, TD2=:fall_delay_s,
        TAU2=:fall_time_constant_s, Gmin_param=:minimum_conductance))
register_network_component!("sffm_voltage_source", SFFMVoltageSource,
    (VO=:offset_V, VA=:amplitude_V, FC=:carrier_frequency_Hz, MDI=:modulation_index, FS=:signal_frequency_Hz))
register_network_component!("sffm_current_source", SFFMCurrentSource,
    (IO=:offset_A, IA=:amplitude_A, FC=:carrier_frequency_Hz, MDI=:modulation_index, FS=:signal_frequency_Hz,
        Gmin_param=:minimum_conductance))
register_network_component!("spice_dc_voltage_source", SpiceDCVoltageSource, (DC=:voltage_V,))
register_network_component!("spice_dc_current_source", SpiceDCCurrentSource,
    (DC=:current_A, Gmin_param=:minimum_conductance))
