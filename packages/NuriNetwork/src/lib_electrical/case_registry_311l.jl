# 작업 311l Semiconductor Switch Selector를 케이스 파일 (CLI) 부품 type으로 등록한다. 이상 스위칭 소자 블록의 키만 받는다
# (N-Channel·P-Channel MOSFET은 자기 type `n_channel_mosfet`, `p_channel_mosfet`을 쓴다).

const EE_SWITCH_SELECTOR_KEYS = (:switching_device, :library_block, :on_resistance_Ohm, :off_conductance_S,
    :threshold_V, :forward_voltage_V, :turn_off_threshold_V, :holding_current_A)

register_network_component!("semiconductor_switch_selector", SemiconductorSwitchSelector,
    NamedTuple{EE_SWITCH_SELECTOR_KEYS}(EE_SWITCH_SELECTOR_KEYS); symbol_keywords=(:switching_device, :library_block))
