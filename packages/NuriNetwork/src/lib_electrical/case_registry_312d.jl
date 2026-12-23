# 작업 312d 부품의 명령행 등록.

const EE_FULLY_DIFFERENTIAL_KEYS = (:gain, :bandwidth_Hz, :differential_input_resistance_Ohm,
    :differential_input_capacitance_F, :common_input_resistance_Ohm, :common_input_capacitance_F, :output_resistance_Ohm,
    :minimum_output_V, :maximum_output_V, :differential_slew_rate_V_s, :common_port_resistance_Ohm, :negative_supply_V,
    :positive_supply_V, :initial_differential_output_V)

register_network_component!("fully_differential_op_amp", FullyDifferentialOpAmp,
    NamedTuple{EE_FULLY_DIFFERENTIAL_KEYS}(EE_FULLY_DIFFERENTIAL_KEYS))
