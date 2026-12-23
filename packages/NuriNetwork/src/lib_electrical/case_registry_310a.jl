# 작업 310a 평균값 변환기를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("average_value_dcdc_converter", AverageValueDCDCConverter,
    (; converter_type=:converter_type, control=:control, efficiency=:efficiency, eta=:efficiency_percent,
        i_vector=:output_currents_A, eta_vector=:efficiencies_percent);
    symbol_keywords=(:converter_type, :control, :efficiency))
register_network_component!("average_value_rectifier", AverageValueRectifier,
    (; V_rated=:rated_voltage_V, P_fixed=:fixed_loss_W))
register_network_component!("average_value_inverter", AverageValueInverter,
    (; frequency=:frequency_Hz, phase_shift=:phase_shift_deg, vratio=:voltage_ratio, P_fixed=:fixed_loss_W,
        V_on=:turn_on_V, V_off=:turn_off_V, off_state_conductance=:off_state_conductance))
