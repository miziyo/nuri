# 작업 310h Winding을 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("winding", Winding,
    (; N=:turns, Rw=:resistance_Ohm, Rl=:leakage_reluctance_1_H, Gp=:parallel_conductance_S,
        i0=:initial_current_A, phi0=:initial_flux_Wb))
