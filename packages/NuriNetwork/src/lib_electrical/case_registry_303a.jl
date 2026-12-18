# 작업 303a 측정 센서를 케이스 파일 (CLI) 부품 type으로 등록한다. 매개변수는 없다.

register_network_component!("current_sensor_three_phase", ThreePhaseCurrentSensor, (;))
register_network_component!("current_voltage_sensor_three_phase", ThreePhaseCurrentVoltageSensor, (;))
register_network_component!("line_voltage_sensor_three_phase", LineVoltageSensor, (;))
register_network_component!("phase_voltage_sensor_three_phase", PhaseVoltageSensor, (;))
register_network_component!("power_sensor", ElectricalPowerSensor, (;))
register_network_component!("power_sensor_three_phase", ThreePhasePowerSensor, (;))
