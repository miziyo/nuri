# 작업 310f 3상 가변 부하를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("variable_load_three_phase", VariableLoadThreePhase,
    (; connection=:connection, VRated=:rated_voltage_V, Pmin=:minimum_power_W);
    symbol_keywords=(:connection,))
register_network_component!("variable_load_lagging_three_phase", VariableLoadLaggingThreePhase,
    (; VRated=:rated_voltage_V, FRated=:frequency_Hz, Pmin=:minimum_power_W, Qmin=:minimum_reactive_power_VA,
        Gpar=:parasitic_conductance_S))
