# 작업 305b CMOS 논리 게이트와 Schmitt Trigger를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("cmos_logic_gate", CMOSLogicGate,
    (; logic=:logic, VIL=:low_input_V, VIH=:high_input_V, Cin=:input_capacitance_F, VOL=:low_output_V,
        VOH=:high_output_V, Rout=:output_resistance_Ohm, Tpd=:propagation_delay_s, initial_output=:initial_output,
        input_model=:input_model);
    symbol_keywords=(:logic, :initial_output, :input_model))
register_network_component!("schmitt_trigger", SchmittTrigger,
    (; VIL=:low_input_V, VIH=:high_input_V, Cin=:input_capacitance_F, VOL=:low_output_V, VOH=:high_output_V,
        Rout=:output_resistance_Ohm, Tpd=:propagation_delay_s, initial_output=:initial_output,
        hold_initial_output=:hold_initial_output);
    symbol_keywords=(:initial_output,))
