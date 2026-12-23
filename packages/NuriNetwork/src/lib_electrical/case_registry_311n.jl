# 작업 311n Timer를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_TIMER_KEYS = (:supply_voltage_V, :low_output_V, :high_output_V, :output_resistance_Ohm,
    :propagation_delay_s, :discharge_on_resistance_Ohm, :discharge_off_resistance_Ohm, :divider_resistance_Ohm)

register_network_component!("timer", ElectricalTimer, NamedTuple{EE_TIMER_KEYS}(EE_TIMER_KEYS))
