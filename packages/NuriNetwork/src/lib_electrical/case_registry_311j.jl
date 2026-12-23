# 작업 311j 3상 전력 부하 2종을 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.

const EE_POWER_LOAD_KEYS = (:rated_frequency_Hz, :minimum_voltage_V, :voltage_time_constant_s, :initial_voltage_V,
    :initial_angle_deg, :parasitic_conductance_S)
const EE_CONSTANT_POWER_LOAD_KEYS = (:active_power_W, :reactive_power_VAr, EE_POWER_LOAD_KEYS...)

register_network_component!("constant_power_load_three_phase", ConstantPowerLoadThreePhase,
    NamedTuple{EE_CONSTANT_POWER_LOAD_KEYS}(EE_CONSTANT_POWER_LOAD_KEYS))
register_network_component!("dynamic_load_three_phase", DynamicLoadThreePhase,
    NamedTuple{EE_POWER_LOAD_KEYS}(EE_POWER_LOAD_KEYS))
