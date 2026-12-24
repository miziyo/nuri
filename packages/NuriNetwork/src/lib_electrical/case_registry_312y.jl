# 작업 312y: SPICE NIGBT 케이스 파일 등록 (키는 Simscape 매개변수 이름).
const EE_SPICE_NIGBT_CASE_KEYS = (; AGD=:AGD, AREA=:AREA, MUN=:MUN, MUP=:MUP, NB=:NB, KF=:KF, KP=:KP, VT=:VT,
    THETA=:THETA, TAU=:TAU, WB=:WB, JSNE=:JSNE, BVF=:BVF, BVN=:BVN, CGS=:CGS, COXD=:COXD, VTD=:VTD,
    initial_charge_C=:initial_charge_C)
register_network_component!("spice_nigbt", SpiceNIGBT, EE_SPICE_NIGBT_CASE_KEYS)
