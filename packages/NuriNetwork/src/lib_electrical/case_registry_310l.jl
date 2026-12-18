# 작업 310l Fault, Fault (Three-Phase)를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("fault", Fault,
    (; R_faulted=:faulted_resistance_Ohm, R_unfaulted=:unfaulted_resistance_Ohm, temporal=:temporal,
        t_fault=:start_time_s, duration=:duration_s, external=:external, threshold=:threshold,
        fault_above=:fault_above, resets=:resets))
register_network_component!("fault_three_phase", FaultThreePhase,
    (; failure_mode=:failure_mode, Rpn=:phase_neutral_resistance_Ohm, Rng=:neutral_ground_resistance_Ohm,
        Gpn=:unfaulted_conductance_S, temporal=:temporal, t_fault=:start_time_s, duration=:duration_s,
        external=:external, threshold=:threshold, fault_above=:fault_above, resets=:resets);
    symbol_keywords=(:failure_mode,))
