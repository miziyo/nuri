# 작업 304e NMOS·PMOS Capacitor를 케이스 파일 (CLI) 부품 type으로 등록한다.

const EE_MOS_CAPACITOR_CASE_KEYS = (; Cox=:oxide_capacitance_F, EG=:band_gap_eV, Vth=:threshold_voltage_V,
    phib=:surface_potential_V, gamma=:body_factor_V05, high_frequency=:high_frequency,
    Tm=:measurement_temperature_K, Ts=:simulation_temperature_K, V0=:initial_voltage_V)

register_network_component!("nmos_capacitor", NMOSCapacitor, EE_MOS_CAPACITOR_CASE_KEYS)
register_network_component!("pmos_capacitor", PMOSCapacitor, EE_MOS_CAPACITOR_CASE_KEYS)
