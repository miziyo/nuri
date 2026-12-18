# 작업 310k Circuit Breaker (with arc)를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("arc_circuit_breaker", ArcCircuitBreaker,
    (; tau=:time_constant_s, P=:cooling_power_W, g0=:initial_conductance_S, threshold=:threshold))
