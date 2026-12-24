# 작업 312o 블록의 케이스 파일 등록.

register_network_component!("gate_multiplexer", GateMultiplexer, (; pulses=:pulses, gate_control=:gate_control);
    symbol_keywords=(:gate_control,))
register_network_component!("node_array_connector", NodeArrayConnector, (; elements=:elements, domain=:domain);
    symbol_keywords=(:domain,))
