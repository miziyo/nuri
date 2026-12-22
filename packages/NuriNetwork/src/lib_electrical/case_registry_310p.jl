# 작업 310p SPICE NPN, SPICE PNP를 케이스 파일 (CLI) 부품 type으로 등록한다.

const EE_SPICE_BJT_CASE_KEYS = (; AREA=:area, SCALE=:scale, IS=:IS, BF=:BF, NF=:NF, VAF=:VAF, IKF=:IKF, ISE=:ISE,
    NE=:NE, BR=:BR, NR=:NR, VAR=:VAR, IKR=:IKR, ISC=:ISC, NC=:NC, RB=:RB, IRB=:IRB, RBM=:RBM, RE=:RE, RC=:RC,
    junction_capacitance=:junction_capacitance, FC=:FC, initial_condition=:initial_condition, ICVBE=:ICVBE,
    ICVCE=:ICVCE, CJE=:CJE, VJE=:VJE, MJE=:MJE, TF=:TF, XTF=:XTF, VTF=:VTF, ITF=:ITF, CJC=:CJC, VJC=:VJC, MJC=:MJC,
    XCJC=:XCJC, TR=:TR, CJS=:CJS, VJS=:VJS, MJS=:MJS, temperature=:temperature, XTB=:XTB, EG=:EG, XTI=:XTI,
    TOFFSET=:TOFFSET, TFIXED=:TFIXED, TMEAS=:TMEAS, GMIN=:GMIN)

register_network_component!("spice_npn", SpiceNPN, EE_SPICE_BJT_CASE_KEYS; symbol_keywords=(:temperature,))
register_network_component!("spice_pnp", SpicePNP, EE_SPICE_BJT_CASE_KEYS; symbol_keywords=(:temperature,))
