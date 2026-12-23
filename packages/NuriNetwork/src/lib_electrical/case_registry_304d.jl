# 작업 304d 트랜지스터 6종을 케이스 파일 (CLI) 부품 type으로 등록한다.

const EE_BIPOLAR_CASE_KEYS = (; parameterization=:parameterization, hfe=:hfe, hoe=:hoe_S, Ic=:collector_current_A, Vce=:collector_emitter_voltage_V,
    datasheet_method=:datasheet_method,
    Vbe=:base_emitter_voltage_V, Ib=:base_current_A, BF=:BF, IS=:IS, VAF=:VAF, BR=:BR,
    Tm=:measurement_temperature_K, RC=:RC, RE=:RE, RB=:RB, CBC=:CBC, CBE=:CBE, TF=:TF, TR=:TR,
    temperature=:temperature, XTB=:XTB, EG=:EG, XTI=:XTI, Ts=:simulation_temperature_K)
const EE_JFET_CASE_KEYS = (; parameterization=:parameterization, Igss=:Igss_A, Idss=:Idss_A,
    Idss_point=:Idss_point_V, small_signal=:small_signal_S, small_signal_point=:small_signal_point_V,
    beta=:beta_A_V2, IS=:IS, Vt0=:Vt0, lambda=:lambda_1_V, Tm=:measurement_temperature_K, capacitance=:capacitance,
    Ciss=:Ciss, Crss=:Crss, Cgs=:Cgs, Cgd=:Cgd, RS=:RS, RD=:RD, temperature=:temperature, EG=:EG, XTI=:XTI,
    dVt0_dT=:dVt0_dT, BEX=:BEX, Ts=:simulation_temperature_K, gate_drain_leakage=:gate_drain_leakage)
const EE_MOSFET_CASE_KEYS = (; parameterization=:parameterization, Rds_on=:Rds_on_Ohm,
    rds_on_includes_terminals=:rds_on_includes_terminals, Id=:drain_current_A,
    Vgs=:gate_source_V, Vth=:Vth, K=:K, lambda=:lambda_1_V, Tm=:measurement_temperature_K, Ciss=:Ciss, Crss=:Crss,
    Coss=:Coss, RS=:RS, RD=:RD, temperature=:temperature, dVth_dT=:dVth_dT, BEX=:BEX,
    Ts=:simulation_temperature_K)

register_network_component!("npn_bipolar_transistor", NPNBipolarTransistor, EE_BIPOLAR_CASE_KEYS;
    symbol_keywords=(:parameterization, :temperature, :datasheet_method))
register_network_component!("pnp_bipolar_transistor", PNPBipolarTransistor, EE_BIPOLAR_CASE_KEYS;
    symbol_keywords=(:parameterization, :temperature, :datasheet_method))
register_network_component!("n_channel_jfet", NChannelJFET, EE_JFET_CASE_KEYS;
    symbol_keywords=(:parameterization, :capacitance, :temperature, :gate_drain_leakage))
register_network_component!("p_channel_jfet", PChannelJFET, EE_JFET_CASE_KEYS;
    symbol_keywords=(:parameterization, :capacitance, :temperature, :gate_drain_leakage))
register_network_component!("n_channel_mosfet", NChannelMOSFET, EE_MOSFET_CASE_KEYS;
    symbol_keywords=(:parameterization, :temperature))
register_network_component!("p_channel_mosfet", PChannelMOSFET, EE_MOSFET_CASE_KEYS;
    symbol_keywords=(:parameterization, :temperature))
