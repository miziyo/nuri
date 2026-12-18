# 경로가 여러 개인 압력 제어 밸브 블록: Pilot-Operated Check, Counterbalance, Pressure-Reducing 3-Way, Shuttle.
# 분야 kind와 유량 키워드 (flow...)는 `pressure_control_blocks.jl`과 같다. 면적은 선형 매개변수화만 지원한다.

"""
    linear_pressure_rule(normally_open, maximum_area_m2, leakage_area_m2, range_Pa, smoothing_factor)

선형 압력 면적 규칙을 검사해 만든다 (`pressure_opening_rule`, 표 없음).
"""
function linear_pressure_rule(normally_open, maximum_area_m2, leakage_area_m2, range_Pa, smoothing_factor)
    return pressure_opening_rule(; normally_open, maximum_area_m2, leakage_area_m2, range_Pa, smoothing_factor,
        pressure_table_Pa=[0.0, 1.0], area_table_m2=[1.0, 2.0])
end

"""
    opening_range(cracking_pressure_Pa, maximum_opening_pressure_Pa)

여는 압력과 완전 열림 압력을 검사해 (p_crack, p_max − p_crack)을 반환한다. 검사: p_max > p_crack.
"""
function opening_range(cracking_pressure_Pa, maximum_opening_pressure_Pa)
    cracking_pressure_Pa = valve_parameter(cracking_pressure_Pa, :cracking_pressure_Pa)
    maximum_opening_pressure_Pa = valve_parameter(maximum_opening_pressure_Pa, :maximum_opening_pressure_Pa)
    if maximum_opening_pressure_Pa <= cracking_pressure_Pa
        throw(ArgumentError("maximum_opening_pressure_Pa must be greater than cracking_pressure_Pa"))
    end
    return cracking_pressure_Pa, maximum_opening_pressure_Pa - cracking_pressure_Pa
end

"""
    pilot_check_valve(kind; pilot_direction=:pilot_to_open, pilot_pressure_spec=:relative_to_a, pilot_ratio=5,
        cracking_pressure_Pa=1e4, maximum_opening_pressure_Pa=2e4, maximum_area_m2=1e-4, leakage_area_m2=1e-10,
        smoothing_factor=0.01, atmospheric_pressure_Pa=101325, keywords...)

파일럿 체크 밸브, 포트 (A, B, X), 경로 A→B. k_p는 파일럿 비다.

- 파일럿 열림: p_c = k_p p_pilot + (p_A − p_B), p_pilot = p_X − p_A (`:relative_to_a`) 또는 p_X − p_atm (`:gauge`).
- 파일럿 닫힘: p_c = −k_p p_pilot + (p_A − p_B), p_pilot = p_X − p_B 또는 p_X − p_atm.

면적은 체크 밸브와 같다: p̂ = (p_c − p_crack)/(p_max − p_crack), 상시 닫힘.
"""
function pilot_check_valve(kind; pilot_direction=:pilot_to_open, pilot_pressure_spec=:relative_to_a, pilot_ratio=5,
        cracking_pressure_Pa=1e4, maximum_opening_pressure_Pa=2e4, maximum_area_m2=1e-4, leakage_area_m2=1e-10,
        smoothing_factor=0.01, atmospheric_pressure_Pa=101325, keywords...)
    pilot_direction = liquid_choice(pilot_direction, :pilot_direction, (:pilot_to_open, :pilot_to_close))
    pilot_pressure_spec = liquid_choice(pilot_pressure_spec, :pilot_pressure_spec, (:relative_to_a, :gauge))
    ratio = positive_valve_parameter(pilot_ratio, :pilot_ratio)
    atmospheric_pressure_Pa = valve_parameter(atmospheric_pressure_Pa, :atmospheric_pressure_Pa)
    cracking_Pa, range_Pa = opening_range(cracking_pressure_Pa, maximum_opening_pressure_Pa)
    # 계수 (s_A, s_B, s_X)와 p_ref를 고른다.
    direction = pilot_direction === :pilot_to_open ? 1.0 : -1.0
    signs = [1.0, -1.0, direction * ratio]
    reference_Pa = 0.0
    if pilot_pressure_spec === :gauge
        reference_Pa = direction * ratio * atmospheric_pressure_Pa
    elseif pilot_direction === :pilot_to_open
        signs[1] -= ratio
    else
        signs[2] += ratio
    end
    control = PressureControl([1, 2, 3], signs, reference_Pa)
    rule = linear_pressure_rule(false, maximum_area_m2, leakage_area_m2, range_Pa, smoothing_factor)
    return pressure_path_valve(kind, [PressurePath(1, 2, control, rule, cracking_Pa)], 3; keywords...)
end

"""
    counterbalance_valve(kind; set_pressure_Pa=5e6, maximum_opening_pressure_Pa=6e6, maximum_area_m2=1e-4,
        leakage_area_m2=1e-10, pilot_ratio=3, back_pressure_ratio=4, check_cracking_pressure_Pa=1e4,
        check_maximum_opening_pressure_Pa=1e5, check_maximum_area_m2=1e-4, smoothing_factor=0.01, keywords...)

카운터밸런스 밸브, 포트 (L 부하, B 배압, P 파일럿). 두 경로가 나란하다.

- 릴리프 L→B: p_c = R_p p_P + p_L − R_b p_B, p̂ = (p_c − p_set)/(p_max − p_set), 상시 닫힘.
- 체크 B→L: p_c = p_B − p_L, p̂ = (p_c − p_crack)/(p_max,check − p_crack), 상시 닫힘.
"""
function counterbalance_valve(kind; set_pressure_Pa=5e6, maximum_opening_pressure_Pa=6e6, maximum_area_m2=1e-4,
        leakage_area_m2=1e-10, pilot_ratio=3, back_pressure_ratio=4, check_cracking_pressure_Pa=1e4,
        check_maximum_opening_pressure_Pa=1e5, check_maximum_area_m2=1e-4, smoothing_factor=0.01, keywords...)
    set_Pa, range_Pa = opening_range(set_pressure_Pa, maximum_opening_pressure_Pa)
    crack_Pa, check_range_Pa = opening_range(check_cracking_pressure_Pa, check_maximum_opening_pressure_Pa)
    pilot_ratio = positive_valve_parameter(pilot_ratio, :pilot_ratio)
    back_pressure_ratio = positive_valve_parameter(back_pressure_ratio, :back_pressure_ratio)
    relief_control = PressureControl([1, 2, 3], [1.0, -back_pressure_ratio, pilot_ratio], 0.0)
    relief_rule = linear_pressure_rule(false, maximum_area_m2, leakage_area_m2, range_Pa, smoothing_factor)
    check_control = PressureControl([2, 1], [1.0, -1.0], 0.0)
    check_rule = linear_pressure_rule(false, check_maximum_area_m2, leakage_area_m2, check_range_Pa, smoothing_factor)
    paths = [PressurePath(1, 2, relief_control, relief_rule, set_Pa), PressurePath(2, 1, check_control, check_rule, crack_Pa)]
    return pressure_path_valve(kind, paths, 3; keywords...)
end

"""
    reducing_three_way_valve(kind; set_pressure_Pa=6e5, pressure_range_Pa=3e4, transition_range_Pa=2e4,
        maximum_area_m2=1e-4, leakage_area_m2=1e-10, smoothing_factor=0.01, set_pressure_control=:constant,
        keywords...)

3방향 감압 밸브, 포트 (P, A, T), 제어 압력 p_c = p_A − p_T.

- 감압 P→A: 상시 열림, p_set, 범위 Δp_reg.
- 릴리프 A→T: 상시 닫힘, p_set,relief = p_set + Δp_reg + Δp_tran, 범위 Δp_reg.

설정 압력이 입력 (`:controlled`)이면 두 경로가 함께 옮겨진다.
"""
function reducing_three_way_valve(kind; set_pressure_Pa=6e5, pressure_range_Pa=3e4, transition_range_Pa=2e4,
        maximum_area_m2=1e-4, leakage_area_m2=1e-10, smoothing_factor=0.01, set_pressure_control=:constant,
        keywords...)
    set_Pa = valve_parameter(set_pressure_Pa, :set_pressure_Pa)
    range_Pa = positive_valve_parameter(pressure_range_Pa, :pressure_range_Pa)
    transition_Pa = nonnegative_valve_parameter(transition_range_Pa, :transition_range_Pa)
    controlled = liquid_choice(set_pressure_control, :set_pressure_control, (:constant, :controlled)) === :controlled
    base_Pa = controlled ? 0.0 : set_Pa
    control = PressureControl([2, 3], [1.0, -1.0], 0.0)
    reducing_rule = linear_pressure_rule(true, maximum_area_m2, leakage_area_m2, range_Pa, smoothing_factor)
    relief_rule = linear_pressure_rule(false, maximum_area_m2, leakage_area_m2, range_Pa, smoothing_factor)
    paths = [
        PressurePath(1, 2, control, reducing_rule, base_Pa),
        PressurePath(2, 3, control, relief_rule, base_Pa + range_Pa + transition_Pa),
    ]
    return pressure_path_valve(kind, paths, 3; set_pressure_control, keywords...)
end

"""
    shuttle_valve(kind; a1b_open_pressure_Pa=-1e4, ab_open_pressure_Pa=1e4, transition_leak_fraction=0.05,
        maximum_area_m2=1e-4, leakage_area_m2=1e-10, smoothing_factor=0.01, keywords...)

셔틀 밸브, 포트 (A, A1, B), 제어 압력 p_c = p_A − p_A1, p̂ = (p_c − p_A1B)/(p_AB − p_A1B).

    S_AB = S_max (1 + 2(1 − f)(p̂ − 1)),  S_A1B = S_max (1 − 2(1 − f) p̂)

f는 전환 중 누설 비다. 두 식은 p̂의 1차식이므로 경로마다 선형 규칙으로 쓴다:
A→B는 상시 닫힘, 0 면적의 p̂₀ = 1 − 1/(2(1 − f))에서 p̂ = 1까지, A1→B는 상시 열림, p̂ = 0에서 p̂₁ = 1/(2(1 − f))까지.
검사: p_AB > p_A1B, S_leak/S_max < f < 0.5.
"""
function shuttle_valve(kind; a1b_open_pressure_Pa=-1e4, ab_open_pressure_Pa=1e4, transition_leak_fraction=0.05,
        maximum_area_m2=1e-4, leakage_area_m2=1e-10, smoothing_factor=0.01, keywords...)
    lower_Pa, span_Pa = opening_range(a1b_open_pressure_Pa, ab_open_pressure_Pa)
    fraction = positive_valve_parameter(transition_leak_fraction, :transition_leak_fraction)
    if fraction >= 0.5 || fraction <= leakage_area_m2 / maximum_area_m2
        throw(ArgumentError("transition_leak_fraction must be in (leakage_area_m2/maximum_area_m2, 0.5)"))
    end
    slope = 2 * (1 - fraction)
    zero_ab = 1 - 1 / slope
    zero_a1b = 1 / slope
    control = PressureControl([1, 2], [1.0, -1.0], 0.0)
    ab_rule = linear_pressure_rule(false, maximum_area_m2, leakage_area_m2, (1 - zero_ab) * span_Pa, smoothing_factor)
    a1b_rule = linear_pressure_rule(true, maximum_area_m2, leakage_area_m2, zero_a1b * span_Pa, smoothing_factor)
    paths = [
        PressurePath(1, 3, control, ab_rule, lower_Pa + zero_ab * span_Pa),
        PressurePath(2, 3, control, a1b_rule, lower_Pa),
    ]
    return pressure_path_valve(kind, paths, 3; keywords...)
end

# ---------------------------------------------------------------- 등온 액체 (IL)

"""
    PilotOperatedCheckValveIL(; keywords...)

파일럿 체크 밸브 (IL), 포트 (A, B, X). 키워드는 `pilot_check_valve`와 IL 유량 키워드다.
"""
PilotOperatedCheckValveIL(; keywords...) = pilot_check_valve(:IL; keywords...)

"""
    CounterbalanceValveIL(; keywords...)

카운터밸런스 밸브 (IL), 포트 (L, B, P). 키워드는 `counterbalance_valve`와 IL 유량 키워드다.
"""
CounterbalanceValveIL(; keywords...) = counterbalance_valve(:IL; keywords...)

"""
    PressureReducingThreeWayValveIL(; keywords...)

3방향 감압 밸브 (IL), 포트 (P, A, T). 키워드는 `reducing_three_way_valve`와 IL 유량 키워드다.
"""
PressureReducingThreeWayValveIL(; keywords...) = reducing_three_way_valve(:IL; keywords...)

"""
    ShuttleValveIL(; keywords...)

셔틀 밸브 (IL), 포트 (A, A1, B). 키워드는 `shuttle_valve`와 IL 유량 키워드다.
"""
ShuttleValveIL(; keywords...) = shuttle_valve(:IL; keywords...)

# ---------------------------------------------------------------- 유압 (H): 계기압, p_atm = 0

"""
    PilotOperatedCheckValveH(; pilot_pressure_spec=:gauge, cracking_pressure_Pa=3e4, maximum_opening_pressure_Pa=1.2e5,
        leakage_area_m2=1e-12, keywords...)

파일럿 체크 밸브 (H), 포트 (A, B, X). 키워드는 `pilot_check_valve`와 H 유량 키워드다.
기본값은 Simscape 블록 매개변수표를 따른다 (파일럿 압력 = p_X).
"""
PilotOperatedCheckValveH(; pilot_pressure_spec=:gauge, cracking_pressure_Pa=3e4, maximum_opening_pressure_Pa=1.2e5,
    leakage_area_m2=1e-12, keywords...) = pilot_check_valve(:H; pilot_pressure_spec, cracking_pressure_Pa,
    maximum_opening_pressure_Pa, leakage_area_m2, atmospheric_pressure_Pa=0, keywords...)

"""
    CounterbalanceValveH(; set_pressure_Pa=5e6, maximum_opening_pressure_Pa=5.5e6, maximum_area_m2=8e-5,
        leakage_area_m2=1e-9, check_cracking_pressure_Pa=3e4, check_maximum_opening_pressure_Pa=1.2e5, keywords...)

카운터밸런스 밸브 (H), 포트 (L, B, P). 키워드는 `counterbalance_valve`와 H 유량 키워드다.
기본값은 Simscape 블록 매개변수표를 따른다 (스프링 1e8 Pa/m × 최대 열림 5 mm = 범위 0.5 MPa). 시간 상수 0.06 s는 아직 없다.
"""
CounterbalanceValveH(; set_pressure_Pa=5e6, maximum_opening_pressure_Pa=5.5e6, maximum_area_m2=8e-5,
    leakage_area_m2=1e-9, check_cracking_pressure_Pa=3e4, check_maximum_opening_pressure_Pa=1.2e5, keywords...) =
    counterbalance_valve(:H; set_pressure_Pa, maximum_opening_pressure_Pa, maximum_area_m2, leakage_area_m2,
        check_cracking_pressure_Pa, check_maximum_opening_pressure_Pa, keywords...)

"""
    PressureReducingThreeWayValveH(; transition_range_Pa=2e5, leakage_area_m2=1e-9, discharge_coefficient=0.6,
        keywords...)

3방향 감압 밸브 (H), 포트 (P, A, T). 키워드는 `reducing_three_way_valve`와 H 유량 키워드다.
기본값은 Simscape 블록 매개변수표를 따른다.
"""
PressureReducingThreeWayValveH(; transition_range_Pa=2e5, leakage_area_m2=1e-9, discharge_coefficient=0.6,
    keywords...) =
    reducing_three_way_valve(:H; transition_range_Pa, leakage_area_m2, discharge_coefficient, keywords...)

"""
    ShuttleValveH(; leakage_area_m2=1e-12, keywords...)

셔틀 밸브 (H), 포트 (A, A1, B). 키워드는 `shuttle_valve`와 H 유량 키워드다.
"""
ShuttleValveH(; leakage_area_m2=1e-12, keywords...) = shuttle_valve(:H; leakage_area_m2, keywords...)

# ---------------------------------------------------------------- 기체 (G), 열 액체 (TL), 습공기 (MA)

"""
    PilotOperatedCheckValveG(; keywords...)

파일럿 체크 밸브 (G), 포트 (A, B, X). 유량은 `LocalRestrictionG`다.
"""
PilotOperatedCheckValveG(; keywords...) = pilot_check_valve(LocalRestrictionG; keywords...)

"""
    PilotOperatedCheckValveTL(; keywords...)

파일럿 체크 밸브 (TL), 포트 (A, B, X). 유량은 `LocalRestrictionTL`다.
"""
PilotOperatedCheckValveTL(; keywords...) = pilot_check_valve(LocalRestrictionTL; keywords...)

"""
    PilotOperatedCheckValveMA(; keywords...)

파일럿 체크 밸브 (MA), 포트 (A, B, X). 유량은 `LocalRestrictionMA`다.
"""
PilotOperatedCheckValveMA(; keywords...) = pilot_check_valve(LocalRestrictionMA; keywords...)

"""
    CounterbalanceValveTL(; keywords...)

카운터밸런스 밸브 (TL), 포트 (L, B, P). 유량은 `LocalRestrictionTL`다.
"""
CounterbalanceValveTL(; keywords...) = counterbalance_valve(LocalRestrictionTL; keywords...)
