# 작업 311m Average-Value Chopper를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_AVERAGE_CHOPPER_KEYS = (:chopper_class, :efficiency, :efficiency_percent, :output_currents_A,
    :efficiencies_percent)

register_network_component!("average_value_chopper", AverageValueChopper,
    NamedTuple{EE_AVERAGE_CHOPPER_KEYS}(EE_AVERAGE_CHOPPER_KEYS); symbol_keywords=(:chopper_class, :efficiency))
