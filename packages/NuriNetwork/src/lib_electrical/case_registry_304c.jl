# 작업 304c Electrical Diode와 SPICE Diode를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("diode_electrical", EEDiode,
    (; model=:model, Vf=:forward_voltage_V, R_on=:on_resistance_Ohm, G_off=:off_conductance_S, zener=:zener,
        BV=:breakdown_voltage_V, R_z=:zener_resistance_Ohm, parameterization=:parameterization, I=:currents_A,
        V=:voltages_V, IS=:saturation_current_A, N=:emission_coefficient, Tm=:measurement_temperature_K,
        Ts=:simulation_temperature_K, EG=:energy_gap_eV, XTI=:saturation_exponent,
        TCV=:breakdown_temperature_coefficient_V_K, series=:series_count, parallel=:parallel_count);
    symbol_keywords=(:model, :parameterization))
register_network_component!("spice_diode", SpiceDiode,
    (; AREA=:area, SCALE=:scale, IS=:IS, IKF=:IKF, ISR=:ISR, N=:N, NR=:NR, M=:M, VJ=:VJ, RS=:RS,
        junction_capacitance=:junction_capacitance, CJO=:CJO, FC=:FC, TT=:TT, V0=:initial_voltage_V,
        breakdown=:breakdown, BV=:BV, IBV=:IBV, IBVL=:IBVL, NBV=:NBV, NBVL=:NBVL, temperature=:temperature, XTI=:XTI,
        EG=:EG, TIKF=:TIKF, TRS1=:TRS1, TRS2=:TRS2, TBV1=:TBV1, TBV2=:TBV2, TFIXED=:TFIXED, TMEAS=:TMEAS,
        TOFFSET=:TOFFSET, GMIN=:GMIN, capacitance_at_terminals=:capacitance_at_terminals);
    symbol_keywords=(:temperature,))

register_network_component!("recovery_diode", RecoveryDiode,
    (; currents_A=:currents_A, voltages_V=:voltages_V, series_resistance_Ohm=:series_resistance_Ohm,
        junction_capacitance_F=:junction_capacitance_F, forward_A=:forward_A, peak_A=:peak_A, slope_A_s=:slope_A_s,
        recovery_s=:recovery_s, initial_voltage_V=:initial_voltage_V, initial_storage_A=:initial_storage_A))
