# 작업 311k Push-Pull Output을 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_PUSH_PULL_KEYS = (:input_scaling_V, :input_offset, :output_resistance_Ohm, :propagation_delay_s,
    :diode_on_resistance_Ohm, :diode_forward_voltage_V, :diode_off_conductance_S, :negative_rail_V, :positive_rail_V,
    :initial_output_V)

register_network_component!("push_pull_output", PushPullOutput, NamedTuple{EE_PUSH_PULL_KEYS}(EE_PUSH_PULL_KEYS))
