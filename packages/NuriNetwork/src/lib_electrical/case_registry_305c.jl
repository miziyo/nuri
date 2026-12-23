# 작업 305c 순차 논리 블록을 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("d_flip_flop", DFlipFlop,
    (; edge=:edge, VIL=:low_input_V, VIH=:high_input_V, Cin=:input_capacitance_F, VOL=:low_output_V,
        VOH=:high_output_V, Rout=:output_resistance_Ohm, Tpd=:propagation_delay_s, initial_output=:initial_output,
        edge_rule=:edge_rule, tHold=:hold_time_s);
    symbol_keywords=(:edge, :initial_output, :edge_rule))
register_network_component!("d_latch", DLatch,
    (; VIL=:low_input_V, VIH=:high_input_V, Cin=:input_capacitance_F, VOL=:low_output_V, VOH=:high_output_V,
        Rout=:output_resistance_Ohm, Tpd=:propagation_delay_s, initial_output=:initial_output);
    symbol_keywords=(:initial_output,))
register_network_component!("sr_latch", SRLatch,
    (; VIL=:low_input_V, VIH=:high_input_V, Cin=:input_capacitance_F, VOL=:low_output_V, VOH=:high_output_V,
        Rout=:output_resistance_Ohm, Tpd=:propagation_delay_s, initial_output=:initial_output,
        output_feedback=:output_feedback);
    symbol_keywords=(:initial_output,))
