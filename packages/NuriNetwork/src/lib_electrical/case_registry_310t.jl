# 작업 310t Variable Gap Capacitor를 케이스 파일 (CLI) 부품 type으로 등록한다.

const EE_VARIABLE_GAP_CAPACITOR_CASE_KEYS = (; plate_area_m2=:plate_area_m2, thickness_m=:thickness_m,
    dielectric=:dielectric, relative_permittivity=:relative_permittivity, youngs_modulus_Pa=:youngs_modulus_Pa,
    initial_voltage_V=:initial_voltage_V)

register_network_component!("variable_gap_capacitor", VariableGapCapacitor, EE_VARIABLE_GAP_CAPACITOR_CASE_KEYS)
