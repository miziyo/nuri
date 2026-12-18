# 작업 320c Battery HIL 인터페이스를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("battery_active_interface", BatteryActiveInterface,
    (; Rcsc=:csc_resistance_Ohm, SOC_in_port=:soc_port, thermal_port=:thermal_port))
register_network_component!("battery_passive_interface", BatteryPassiveInterface,
    (; current_port=:current_port, SOC_in_port=:soc_port, thermal_port=:thermal_port))
register_network_component!("battery_passive_balancing_interface", BatteryPassiveBalancingInterface,
    (; balancingCircuitCount=:circuit_count))
