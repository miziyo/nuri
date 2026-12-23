# 작업 310q SPICE NJFET, SPICE PJFET을 케이스 파일 (CLI) 부품 type으로 등록한다.

const EE_SPICE_JFET_CASE_KEYS = (; AREA=:area, SCALE=:scale, VTO=:VTO, BETA=:BETA, LAMBDA=:LAMBDA, IS=:IS, RD=:RD,
    RS=:RS, N=:N, junction_capacitance=:junction_capacitance, CGS=:CGS, CGD=:CGD, VJ=:VJ, M=:M, FC=:FC,
    initial_condition=:initial_condition, ICVDS=:ICVDS, ICVGS=:ICVGS, temperature=:temperature, XTI=:XTI, EG=:EG,
    TFIXED=:TFIXED, TMEAS=:TMEAS, TOFFSET=:TOFFSET, GMIN=:GMIN, beta_temperature_scaling=:beta_temperature_scaling)

register_network_component!("spice_njfet", SpiceNJFET, EE_SPICE_JFET_CASE_KEYS; symbol_keywords=(:temperature,))
register_network_component!("spice_pjfet", SpicePJFET, EE_SPICE_JFET_CASE_KEYS; symbol_keywords=(:temperature,))
