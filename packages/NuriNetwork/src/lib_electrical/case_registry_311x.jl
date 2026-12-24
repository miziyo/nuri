# 작업 311x H-Bridge를 케이스 파일 (CLI) 부품 type으로 등록한다. 키는 생성자 키워드와 같다.
# 3상 변압기 포화 키 (saturation, saturation_currents_pu, saturation_fluxes_pu)는 311p·311q 등록에 있다.

const EE_H_BRIDGE_KEYS = (:simulation, :freewheeling, :regenerative_braking, :output_voltage_V, :on_resistance_Ohm,
    :diode_on_resistance_Ohm, :off_conductance_S, :enable_threshold_V, :pwm_amplitude_V, :reverse_threshold_V,
    :brake_threshold_V)

register_network_component!("h_bridge", HBridge, NamedTuple{EE_H_BRIDGE_KEYS}(EE_H_BRIDGE_KEYS);
    symbol_keywords=(:simulation, :freewheeling, :regenerative_braking))

const EE_AVERAGE_VSC_KEYS = (:losses, :fixed_loss_W, :switching_coefficient, :conduction_coefficient_V,
    :conduction_coefficient_Ohm, :neutral_conductance_S, :input, :rated_frequency_Hz, :loss_table_W,
    :loss_table_currents_A, :nominal_dc_voltage_V)

register_network_component!("average_value_voltage_source_converter_three_phase",
    AverageValueVoltageSourceConverterThreePhase, NamedTuple{EE_AVERAGE_VSC_KEYS}(EE_AVERAGE_VSC_KEYS);
    symbol_keywords=(:losses, :input))
