# 작업 310v Load Flow Source를 케이스 파일 (CLI) 부품 type으로 등록한다.

const EE_LOAD_FLOW_SOURCE_CASE_KEYS = (; source_type=:source_type, V=:line_voltage_rms_V, f=:frequency_Hz,
    terminal_voltage_pu=:terminal_voltage_pu, source_voltage_pu=:source_voltage_pu,
    source_phase_deg=:source_phase_deg, impedance=:impedance, Ssc=:short_circuit_power_VA, XR=:xr_ratio,
    R=:resistance_Ohm, L=:inductance_H, G=:parasitic_conductance_S)

register_network_component!("load_flow_source", LoadFlowSource, EE_LOAD_FLOW_SOURCE_CASE_KEYS;
    symbol_keywords=(:source_type, :impedance))
