# 작업 311b Solenoid를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_SOLENOID_KEYS = (:direction, :forces_N, :strokes_m, :rated_voltage_V, :rated_current_A, :spring_constant_N_m,
    :spring_zero_stroke_m, :damping_N_s_m, :plunger_mass_kg, :maximum_stroke_m, :contact_stiffness_N_m,
    :contact_damping_N_s_m, :initial_stroke_m, :initial_current_A, :frozen_stop_inductance)

register_network_component!("solenoid", Solenoid, NamedTuple{EE_SOLENOID_KEYS}(EE_SOLENOID_KEYS);
    symbol_keywords=(:direction,))
