# 작업 304a 이상 스위칭 반도체를 케이스 파일 (CLI) 부품 type으로 등록한다.

const EE_DEVICE_KEYS = (R_on=:on_resistance_Ohm, G_off=:off_conductance_S, Vth=:threshold_V)

register_network_component!("ideal_semiconductor_switch", IdealSemiconductorSwitch, EE_DEVICE_KEYS)
register_network_component!("mosfet_ideal_switching", IdealMOSFET, EE_DEVICE_KEYS)
register_network_component!("igbt_ideal_switching", IdealIGBT, (; EE_DEVICE_KEYS..., Vf=:forward_voltage_V))
register_network_component!("gto", GTO, (; EE_DEVICE_KEYS..., Vgt_off=:turn_off_threshold_V, Vf=:forward_voltage_V,
    I_hold=:holding_current_A))
register_network_component!("thyristor_piecewise_linear", PiecewiseLinearThyristor,
    (; EE_DEVICE_KEYS..., Vf=:forward_voltage_V, I_hold=:holding_current_A))
register_network_component!("half_bridge_ideal_switching", HalfBridge, (; EE_DEVICE_KEYS...,
    Vf_diode=:diode_forward_voltage_V, R_on_diode=:diode_on_resistance_Ohm, G_off_diode=:diode_off_conductance_S))
