# 작업 311g Three-Level Converter (Three-Phase)를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

register_network_component!("three_level_converter_three_phase", ThreeLevelConverterThreePhase,
    NamedTuple{EE_CONVERTER_THREE_PHASE_KEYS}(EE_CONVERTER_THREE_PHASE_KEYS);
    symbol_keywords=(:switching_device, :snubber))
