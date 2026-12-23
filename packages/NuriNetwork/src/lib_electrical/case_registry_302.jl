# 작업 302 스위치와 계전기를 케이스 파일 (CLI) 부품 type으로 등록한다.

const EE_SWITCH_KEYS = (R_closed=:closed_resistance_Ohm, G_open=:open_conductance_S, Threshold=:threshold)
const EE_RELAY_KEYS = (R_coil=:coil_resistance_Ohm, L_coil=:coil_inductance_H, I_pull=:pull_in_current_A,
    I_drop=:drop_out_current_A, R_closed=:closed_resistance_Ohm, G_open=:open_conductance_S, i0=:initial_current_A,
    signed_coil_current=:signed_coil_current)

register_network_component!("spdt_switch", SPDTSwitch, EE_SWITCH_KEYS)
register_network_component!("dpst_switch", DPSTSwitch, EE_SWITCH_KEYS)
register_network_component!("dpdt_switch", DPDTSwitch, EE_SWITCH_KEYS)
register_network_component!("spst_switch_three_phase", ThreePhaseSPSTSwitch, EE_SWITCH_KEYS)
register_network_component!("spdt_switch_three_phase", ThreePhaseSPDTSwitch, EE_SWITCH_KEYS)
register_network_component!("circuit_breaker", CircuitBreaker, (; EE_SWITCH_KEYS..., opening=:opening);
    symbol_keywords=(:opening,))
register_network_component!("circuit_breaker_three_phase", ThreePhaseSPSTSwitch, EE_SWITCH_KEYS)
register_network_component!("spmt_switch", SPMTSwitch,
    (throw_count=:throw_count, R_closed=:closed_resistance_Ohm, G_open=:open_conductance_S))
register_network_component!("fuse", Fuse, (I_rated=:rated_current_A, k_blow=:blow_current_multiple,
    t_blow=:blow_time_s, R_closed=:closed_resistance_Ohm, G_open=:open_conductance_S, melting=:melting);
    symbol_keywords=(:melting,))
register_network_component!("spst_relay", SPSTRelay, EE_RELAY_KEYS)
register_network_component!("spdt_relay", SPDTRelay, EE_RELAY_KEYS)
register_network_component!("voltage_controlled_switch", VoltageControlledSwitch,
    (VT=:threshold_V, VH=:hysteresis_V, RON=:on_resistance_Ohm, ROFF=:off_resistance_Ohm))
register_network_component!("current_controlled_switch", CurrentControlledSwitch,
    (IT=:threshold_A, IH=:hysteresis_A, RON=:on_resistance_Ohm, ROFF=:off_resistance_Ohm))
register_network_component!("spice_resistor", SpiceResistor, (R=:resistance_Ohm, SCALE=:scale,
    TC1=:first_coefficient_1_K, TC2=:second_coefficient_1_K2, T=:temperature_K, TNOM=:nominal_temperature_K))
