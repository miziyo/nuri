# 작업 320b Battery Cyclers (Charger, Discharger, Cycler)를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("battery_charger", BatteryCharger,
    (; charging_current=:charging_current_A, voltage_threshold=:voltage_threshold_V,
        charging_voltage=:charging_voltage_V, current_threshold=:current_threshold_A))
register_network_component!("battery_discharger", BatteryDischarger,
    (; discharging_current=:discharging_current_A, voltage_threshold=:voltage_threshold_V))
register_network_component!("battery_cycler", BatteryCycler,
    (; current_option=:current_option, configuration_option=:configuration);
    symbol_keywords=(:current_option, :configuration))
