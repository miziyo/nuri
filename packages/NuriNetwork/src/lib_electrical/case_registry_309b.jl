# 작업 309b Coupled Lines (Pair), Coupled Lines (Three-Phase)를 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("coupled_lines_pair", CoupledLinesPair,
    (; parameterization=:parameterization, L=:line_inductance_H, L_lines=:line_inductances_H,
        Lm=:mutual_inductance_H, R=:line_resistance_Ohm, R_lines=:line_resistances_Ohm, Rm=:mutual_resistance_Ohm,
        G=:leakage_conductance_S, G_lines=:leakage_conductances_S);
    symbol_keywords=(:parameterization,))
register_network_component!("coupled_lines_three_phase", CoupledLinesThreePhase,
    (; parameterization=:parameterization, L=:line_inductance_H, L_lines=:line_inductances_H,
        Lm=:mutual_inductance_H, Lm_lines=:mutual_inductances_H, R=:line_resistance_Ohm,
        R_lines=:line_resistances_Ohm, Rm=:mutual_resistance_Ohm, Rm_lines=:mutual_resistances_Ohm,
        G=:leakage_conductance_S, G_lines=:leakage_conductances_S);
    symbol_keywords=(:parameterization,))
