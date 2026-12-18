# 작업 309a Center-Tapped Transformer, Transmission Line을 케이스 파일 (CLI) 부품 type으로 등록한다.

register_network_component!("center_tapped_transformer", CenterTappedTransformer,
    (; modeling=:modeling, n=:winding_ratio, T=:center_tap, Rw1=:primary_resistance_Ohm, L1=:primary_leakage_H,
        Rw2=:secondary_resistance_Ohm, L2=:secondary_leakage_H, Rm=:magnetizing_resistance_Ohm,
        Lm=:magnetizing_inductance_H);
    symbol_keywords=(:modeling,))
register_network_component!("transmission_line", TransmissionLine,
    (; model=:model, parameterization=:parameterization, Z0=:characteristic_impedance_Ohm, L=:inductance_H_m,
        C=:capacitance_F_m, R=:resistance_Ohm_m, G=:conductance_S_m, length=:length_m, N=:segments);
    symbol_keywords=(:model, :parameterization))
