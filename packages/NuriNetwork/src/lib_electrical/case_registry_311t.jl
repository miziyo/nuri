# 작업 311t Tap-Changing Transformer를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_TAP_CHANGING_KEYS = (:turns_ratio, :primary_leakage_inductance_H, :secondary_leakage_inductance_H,
    :core_loss_resistance_Ohm, :magnetizing_inductance_H, :primary_resistance_Ohm, :secondary_resistance_Ohm,
    :primary_leakage_conductance_S, :secondary_leakage_conductance_S, :tap_location, :minimum_tap, :maximum_tap,
    :change_per_tap_percent, :control_threshold, :initial_tap)

register_network_component!("tap_changing_transformer", TapChangingTransformer,
    NamedTuple{EE_TAP_CHANGING_KEYS}(EE_TAP_CHANGING_KEYS); symbol_keywords=(:tap_location,))
