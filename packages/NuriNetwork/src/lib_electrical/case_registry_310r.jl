# 작업 310r SPICE NMOS, SPICE PMOS를 케이스 파일 (CLI) 부품 type으로 등록한다.

const EE_SPICE_MOS_CASE_KEYS = (; level=:level, AREA=:area, SCALE=:scale, L=:L, W=:W, LD=:LD, KP=:KP, VTO=:VTO,
    GAMMA=:GAMMA, PHI=:PHI, LAMBDA=:LAMBDA, IS=:IS, JS=:JS, N=:N, AD=:AD, AS=:AS, PD=:PD, PS=:PS, RD=:RD, RS=:RS,
    RSH=:RSH, NRD=:NRD, NRS=:NRS, TOX=:TOX, NSUB=:NSUB, U0=:U0, THETA=:THETA, ETA=:ETA, KAPPA=:KAPPA, VMAX=:VMAX,
    NFS=:NFS, XJ=:XJ, DELTA=:DELTA, junction_capacitance=:junction_capacitance, CBD=:CBD, CBS=:CBS, CJ=:CJ, MJ=:MJ,
    CJSW=:CJSW, MJSW=:MJSW, PB=:PB, FC=:FC, CGSO=:CGSO, CGDO=:CGDO, CGBO=:CGBO,
    intrinsic_capacitance=:intrinsic_capacitance, initial_condition=:initial_condition, ICVDS=:ICVDS, ICVGS=:ICVGS,
    ICVBS=:ICVBS, temperature=:temperature, TFIXED=:TFIXED, TOFFSET=:TOFFSET, GMIN=:GMIN)

register_network_component!("spice_nmos", SpiceNMOS, EE_SPICE_MOS_CASE_KEYS;
    symbol_keywords=(:temperature, :intrinsic_capacitance))
register_network_component!("spice_pmos", SpicePMOS, EE_SPICE_MOS_CASE_KEYS;
    symbol_keywords=(:temperature, :intrinsic_capacitance))
