# 작업 310n Constant Current Load (Three-Phase)를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("constant_current_load_three_phase", ConstantCurrentLoadThreePhase,
    (; I_rms=:current_rms_A, V_min=:minimum_line_voltage_V, t_fault=:fault_time_s, G_oc=:open_circuit_conductance_S,
        neutral=:neutral); symbol_keywords=(:neutral,))
