# 작업 303d 회전 위치 센서를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("resolver", Resolver,
    (; parameterization=:parameterization, ratio=:transformation_ratio, Rp=:rotor_resistance_Ohm,
        Rs=:stator_resistance_Ohm, Xp=:rotor_reactance_Ohm, Xs=:stator_reactance_Ohm, frequency=:frequency_Hz,
        Lp=:rotor_inductance_H, Ls=:stator_inductance_H, k=:coupling, N=:pole_pairs);
    symbol_keywords=(:parameterization,))
register_network_component!("incremental_shaft_encoder", IncrementalShaftEncoder,
    (; pulses_per_revolution=:pulses_per_revolution, amplitude=:amplitude_V, index_offset=:index_offset_rad,
        offset_is_initial_angle=:offset_is_initial_angle))
const EE_MAGNETIC_SENSOR_KEYS = (Ax=:x_amplitude_V, Ay=:y_amplitude_V, Vx0=:x_offset_V, Vy0=:y_offset_V,
    beta=:quadrature_error_rad, output=:output)
register_network_component!("hall_effect_rotary_encoder", HallEffectRotaryEncoder, EE_MAGNETIC_SENSOR_KEYS;
    symbol_keywords=(:output,))
register_network_component!("inductive_rotor_position_sensor", InductiveRotorPositionSensor,
    (; EE_MAGNETIC_SENSOR_KEYS..., N=:pole_pairs, K=:tumbling_V, positive_angle=:positive_angle);
    symbol_keywords=(:output,))
