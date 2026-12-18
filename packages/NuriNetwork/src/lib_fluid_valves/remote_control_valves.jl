# 유압 원격 제어 밸브: Hydraulically Operated Remote Control Valve (H).
# 파일럿 포트 X의 압력 (계기압)이 열림 압력 p_crack에서 p_max까지 오르는 동안 통로 면적이 선형으로 바뀐다.
# 압력 제어 밸브 틀 (`PressureControlledValve`)에 포트 3 (X)을 제어 포트로 넘긴다.

"""
    HydraulicRemoteControlValveH(; valve_type=:normally_closed, maximum_area_m2=1e-4, cracking_pressure_Pa=0.3e5,
        maximum_pressure_Pa=1.2e5, leakage_area_m2=1e-9, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12, smoothing_factor=0, opening_dynamics=false,
        time_constant_s=0.1)

포트 (A, B, X). 유량은 A → B이고 X로는 흐름이 없다. p = p_X (계기압), k = (S_max − S_leak)/(p_max − p_crack):

- 상시 닫힘: S = S_leak (p ≤ p_crack), S_leak + k (p − p_crack) (사이), S_max (p ≥ p_max).
- 상시 열림: S = S_max (p ≤ p_crack), S_max − k (p − p_crack) (사이), S_leak (p ≥ p_max).

열림 동역학이 있으면 dS/dt = (S(p) − S)/τ다. 문서 식은 꺾인 직선이라 매끈하게 하기 기본값은 0이다.
검사: p_max > p_crack, 0 < S_leak < S_max.
"""
function HydraulicRemoteControlValveH(; valve_type=:normally_closed, maximum_area_m2=1e-4, cracking_pressure_Pa=0.3e5,
        maximum_pressure_Pa=1.2e5, leakage_area_m2=1e-9, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12, smoothing_factor=0, opening_dynamics=false,
        time_constant_s=0.1)
    valve_type = liquid_choice(valve_type, :valve_type, (:normally_closed, :normally_open))
    cracking_pressure_Pa = valve_parameter(cracking_pressure_Pa, :cracking_pressure_Pa)
    maximum_pressure_Pa = valve_parameter(maximum_pressure_Pa, :maximum_pressure_Pa)
    if maximum_pressure_Pa <= cracking_pressure_Pa
        throw(ArgumentError("maximum_pressure_Pa must be greater than cracking_pressure_Pa"))
    end
    rule = pressure_opening_rule(; normally_open=valve_type === :normally_open, maximum_area_m2, leakage_area_m2,
        range_Pa=maximum_pressure_Pa - cracking_pressure_Pa, smoothing_factor, pressure_table_Pa=[0, 1],
        area_table_m2=[1, 2])
    flow = hydraulic_valve_flow(; discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    opening_dynamics = liquid_flag(opening_dynamics, :opening_dynamics)
    time_constant_s = positive_valve_parameter(time_constant_s, :time_constant_s)
    # 제어 압력 p_c = p_X (유압 압력은 계기압이라 기준 0).
    return PressureControlledValve(rule, [3], [1.0], 0.0, cracking_pressure_Pa, false, opening_dynamics,
        time_constant_s, 3, flow)
end
