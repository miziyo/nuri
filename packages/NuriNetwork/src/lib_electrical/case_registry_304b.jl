# 작업 304b 게이트 구동기, Current Limiter, Optocoupler를 케이스 파일 (CLI) 부품 type으로 등록한다.

const EE_DRIVER_KEYS = (input=:input, logic1=:logic1, logic0=:logic0, logic1_V=:logic1_V, logic0_V=:logic0_V,
    Von=:on_voltage_V, Voff=:off_voltage_V, parameterization=:parameterization, R_on=:on_resistance_Ohm,
    R_off=:off_resistance_Ohm, rise_time=:rise_time_s, fall_time=:fall_time_s, C_load=:load_capacitance_F)

register_network_component!("gate_driver", GateDriver,
    (; EE_DRIVER_KEYS..., delay_on=:turn_on_delay_s, delay_off=:turn_off_delay_s, start_active=:start_active);
    symbol_keywords=(:input, :parameterization))
register_network_component!("half_bridge_driver", HalfBridgeDriver,
    (; EE_DRIVER_KEYS..., tpLH=:low_side_delay_s, tdLH=:high_side_dead_time_s, tpHL=:high_side_delay_s,
        tdHL=:low_side_dead_time_s, dead_time_after_delay=:dead_time_after_delay);
    symbol_keywords=(:input, :parameterization))
register_network_component!("current_limiter", CurrentLimiter,
    (; limiter=:limiter, i_lim=:current_limit_A, i_lim_reverse=:reverse_current_limit_A, v_lim=:limit_voltage_V,
        g_lim=:limit_conductance_S, thermal_port=:thermal_port, mass=:thermal_mass_J_K,
        T_init=:initial_temperature_K);
    symbol_keywords=(:limiter,))
register_network_component!("optocoupler", Optocoupler,
    (; CTR=:current_transfer_ratio, parameterization=:parameterization, I=:currents_A, V=:voltages_V,
        IS=:saturation_current_A, N=:emission_coefficient, RS=:series_resistance_Ohm,
        Tm=:measurement_temperature_K);
    symbol_keywords=(:parameterization,))
