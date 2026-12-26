# 압력 제어 밸브 블록 22개: Pressure Relief, Check, Pressure-Reducing, Pressure Compensator.
# 분야 kind는 :IL, :H 또는 국부 조임 타입 (LocalRestrictionG, LocalRestrictionTL, LocalRestrictionMA, LocalRestriction2P)이다.
# 유량 키워드 (flow...)는 분야의 유량 설정으로 그대로 넘긴다:
# - IL: discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf, pressure_recovery=false.
# - H: discharge_coefficient=0.7, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=12.
# - G, MA, 2P: port_area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999. 2P는 pressure_recovery=false도 받는다.
# - TL: port_area_m2=0.01, discharge_coefficient=0.64, critical_reynolds=150, pressure_recovery=true.

"""
    pressure_valve_flow(kind, largest_area_m2; flow...)

분야 kind의 유량 설정을 만든다. 검사: 최대 면적 < 포트 면적.
"""
pressure_valve_flow(::Val{:IL}, largest_area_m2; flow...) = liquid_valve_flow(; flow..., largest_area_m2)
pressure_valve_flow(::Val{:H}, largest_area_m2; flow...) = hydraulic_valve_flow(; flow...)

function pressure_valve_flow(::Val{R}, largest_area_m2; port_area_m2=0.01, flow...) where {R}
    return domain_valve_flow(R; port_area_m2, largest_area_m2, flow...)
end

"""
    pressure_valve(kind; normally_open, control, set_Pa, range_Pa, maximum_area_m2, leakage_area_m2,
        parameterization=:linear, pressure_table_Pa, area_table_m2, smoothing_factor=0.01,
        set_pressure_control=:constant, opening_dynamics=false, time_constant_s=0.1, atmospheric_pressure_Pa=101325,
        port_count=2, flow...)

면적 규칙과 유량 설정을 묶어 `PressureControlledValve`를 만든다. `set_pressure_control = :controlled`이면 p_set은 입력이다.
"""
function pressure_valve(kind; normally_open, control, set_Pa, range_Pa, maximum_area_m2, leakage_area_m2,
        parameterization=:linear, pressure_table_Pa, area_table_m2, smoothing_factor=0.01,
        set_pressure_control=:constant, opening_dynamics=false, time_constant_s=0.1, atmospheric_pressure_Pa=101325,
        port_count=2, flow...)
    rule = pressure_opening_rule(; normally_open, parameterization, maximum_area_m2, leakage_area_m2, range_Pa,
        smoothing_factor, pressure_table_Pa, area_table_m2)
    valve_flow = pressure_valve_flow(Val(kind), rule.maximum_area_m2; flow...)
    set_pressure_control = liquid_choice(set_pressure_control, :set_pressure_control, (:constant, :controlled))
    return pressure_controlled_valve(valve_flow, rule; control, set_Pa, controlled_set=set_pressure_control === :controlled,
        opening_dynamics, time_constant_s, port_count, atmospheric_pressure_Pa)
end

"""
    opening_pressure_control(pressure_spec)

여는 압력 기준을 고른다: `:differential` (p_A − p_B) 또는 `:port_a` (p_A 계기압).
"""
function opening_pressure_control(pressure_spec)
    return liquid_choice(pressure_spec, :pressure_spec, (:differential, :port_a))
end

"""
    relief_valve(kind; pressure_spec=:differential, set_pressure_Pa=nothing, pressure_range_Pa=1e5,
        maximum_area_m2=1e-4, leakage_area_m2=1e-10, parameterization=:linear,
        pressure_table_Pa=[2e5, 4e5, 6e5, 8e5, 1e6, 1.2e6], area_table_m2=[1e-10, 2e-6, 4e-6, 6e-6, 8e-6, 1e-5],
        keywords...)

릴리프 밸브: 상시 닫힘, p̂ = (p_c − p_set)/Δp_range. p_set 기본값은 차압이면 0, 포트 A 계기압이면 0.1 MPa다.
"""
function relief_valve(kind; pressure_spec=:differential, set_pressure_Pa=nothing, pressure_range_Pa=1e5,
        maximum_area_m2=1e-4, leakage_area_m2=1e-10, parameterization=:linear,
        pressure_table_Pa=[2e5, 4e5, 6e5, 8e5, 1e6, 1.2e6], area_table_m2=[1e-10, 2e-6, 4e-6, 6e-6, 8e-6, 1e-5],
        keywords...)
    control = opening_pressure_control(pressure_spec)
    if set_pressure_Pa === nothing
        set_pressure_Pa = control === :differential ? 0.0 : 1e5
    end
    return pressure_valve(kind; normally_open=false, control, set_Pa=set_pressure_Pa, range_Pa=pressure_range_Pa,
        maximum_area_m2, leakage_area_m2, parameterization, pressure_table_Pa, area_table_m2, keywords...)
end

"""
    check_valve(kind; pressure_spec=:differential, cracking_pressure_Pa=nothing, maximum_opening_pressure_Pa=nothing,
        maximum_area_m2=1e-4, leakage_area_m2=1e-12, parameterization=:linear,
        pressure_table_Pa=[1e4, 3e4, 5e4, 7e4, 1e5], area_table_m2=[1e-12, 2.5e-5, 5e-5, 7.5e-5, 1e-4], keywords...)

체크 밸브: 상시 닫힘, p̂ = (p_c − p_crack)/(p_max − p_crack).
기본값은 차압이면 p_crack = 0.01 MPa, p_max = 0.1 MPa, 포트 A 계기압이면 0.1 MPa, 0.2 MPa다. 검사: p_max > p_crack.
"""
function check_valve(kind; pressure_spec=:differential, cracking_pressure_Pa=nothing, maximum_opening_pressure_Pa=nothing,
        maximum_area_m2=1e-4, leakage_area_m2=1e-12, parameterization=:linear,
        pressure_table_Pa=[1e4, 3e4, 5e4, 7e4, 1e5], area_table_m2=[1e-12, 2.5e-5, 5e-5, 7.5e-5, 1e-4], keywords...)
    control = opening_pressure_control(pressure_spec)
    if cracking_pressure_Pa === nothing
        cracking_pressure_Pa = control === :differential ? 1e4 : 1e5
    end
    if maximum_opening_pressure_Pa === nothing
        maximum_opening_pressure_Pa = control === :differential ? 1e5 : 2e5
    end
    cracking_pressure_Pa = valve_parameter(cracking_pressure_Pa, :cracking_pressure_Pa)
    maximum_opening_pressure_Pa = valve_parameter(maximum_opening_pressure_Pa, :maximum_opening_pressure_Pa)
    if maximum_opening_pressure_Pa <= cracking_pressure_Pa
        throw(ArgumentError("maximum_opening_pressure_Pa must be greater than cracking_pressure_Pa"))
    end
    return pressure_valve(kind; normally_open=false, control, set_Pa=cracking_pressure_Pa,
        range_Pa=maximum_opening_pressure_Pa - cracking_pressure_Pa, maximum_area_m2, leakage_area_m2, parameterization,
        pressure_table_Pa, area_table_m2, keywords...)
end

"""
    reducing_valve(kind; set_pressure_Pa=1e5, pressure_range_Pa=1e6, maximum_area_m2=1e-4, leakage_area_m2=1e-10,
        parameterization=:linear, pressure_table_Pa=[2e5, 4e5, 6e5, 8e5, 1e6, 1.2e6],
        area_table_m2=[1e-5, 8e-6, 6e-6, 4e-6, 2e-6, 1e-10], keywords...)

감압 밸브: 상시 열림, 제어 압력은 p_B 계기압, S = S_max − p̂_s (S_max − S_leak).
"""
function reducing_valve(kind; set_pressure_Pa=1e5, pressure_range_Pa=1e6, maximum_area_m2=1e-4, leakage_area_m2=1e-10,
        parameterization=:linear, pressure_table_Pa=[2e5, 4e5, 6e5, 8e5, 1e6, 1.2e6],
        area_table_m2=[1e-5, 8e-6, 6e-6, 4e-6, 2e-6, 1e-10], keywords...)
    return pressure_valve(kind; normally_open=true, control=:port_b, set_Pa=set_pressure_Pa, range_Pa=pressure_range_Pa,
        maximum_area_m2, leakage_area_m2, parameterization, pressure_table_Pa, area_table_m2, keywords...)
end

"""
    compensator_valve(kind; valve_specification=:normally_open, set_pressure_Pa=0, pressure_range_Pa=1e5,
        maximum_area_m2=1e-4, leakage_area_m2=1e-10, parameterization=:linear,
        pressure_table_Pa=[2e5, 4e5, 6e5, 8e5, 1e6, 1.2e6], area_table_m2=[1e-5, 8e-6, 6e-6, 4e-6, 2e-6, 1e-10],
        keywords...)

압력 보상 밸브: 포트 (A, B, X, Y), 제어 압력 p_X − p_Y. X, Y로는 흐름이 없다.
`:normally_open`은 감압처럼, `:normally_closed`는 릴리프처럼 움직인다.
"""
function compensator_valve(kind; valve_specification=:normally_open, set_pressure_Pa=0, pressure_range_Pa=1e5,
        maximum_area_m2=1e-4, leakage_area_m2=1e-10, parameterization=:linear,
        pressure_table_Pa=[2e5, 4e5, 6e5, 8e5, 1e6, 1.2e6], area_table_m2=[1e-5, 8e-6, 6e-6, 4e-6, 2e-6, 1e-10],
        keywords...)
    specification = liquid_choice(valve_specification, :valve_specification, (:normally_open, :normally_closed))
    return pressure_valve(kind; normally_open=specification === :normally_open, control=:xy, set_Pa=set_pressure_Pa,
        range_Pa=pressure_range_Pa, maximum_area_m2, leakage_area_m2, parameterization, pressure_table_Pa,
        area_table_m2, port_count=4, keywords...)
end

# ---------------------------------------------------------------- 등온 액체 (IL)

"""
    PressureReliefValveIL(; pressure_spec=:differential, set_pressure_Pa=nothing, pressure_range_Pa=1e5,
        maximum_area_m2=1e-4, leakage_area_m2=1e-10, parameterization=:linear, pressure_table_Pa, area_table_m2,
        smoothing_factor=0.01, set_pressure_control=:constant, opening_dynamics=false, time_constant_s=0.1,
        discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf, pressure_recovery=false)

릴리프 밸브 (IL). 면적은 `relief_valve`, 유량은 `liquid_orifice_mass_flow`다.
"""
PressureReliefValveIL(; keywords...) = relief_valve(:IL; keywords...)

"""
    CheckValveIL(; pressure_spec=:differential, cracking_pressure_Pa=nothing, maximum_opening_pressure_Pa=nothing,
        maximum_area_m2=1e-4, leakage_area_m2=1e-12, smoothing_factor=0.01, opening_dynamics=false,
        time_constant_s=0.1, discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf,
        pressure_recovery=false)

체크 밸브 (IL). 면적은 `check_valve`, 유량은 `liquid_orifice_mass_flow`다.
"""
CheckValveIL(; keywords...) = check_valve(:IL; keywords...)

"""
    PressureReducingValveIL(; set_pressure_Pa=1e5, pressure_range_Pa=1e6, maximum_area_m2=1e-4,
        leakage_area_m2=1e-10, smoothing_factor=0.01, set_pressure_control=:constant, opening_dynamics=false,
        time_constant_s=0.1, discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf,
        pressure_recovery=false)

감압 밸브 (IL). 면적은 `reducing_valve`, 유량은 `liquid_orifice_mass_flow`다.
"""
PressureReducingValveIL(; keywords...) = reducing_valve(:IL; keywords...)

"""
    PressureCompensatorValveIL(; valve_specification=:normally_open, set_pressure_Pa=0, pressure_range_Pa=1e5,
        maximum_area_m2=1e-4, leakage_area_m2=1e-10, smoothing_factor=0.01, set_pressure_control=:constant,
        opening_dynamics=false, time_constant_s=0.1, discharge_coefficient=0.64, critical_reynolds=150,
        port_area_m2=Inf, pressure_recovery=false)

압력 보상 밸브 (IL), 포트 (A, B, X, Y). 면적은 `compensator_valve`다.
"""
PressureCompensatorValveIL(; keywords...) = compensator_valve(:IL; keywords...)

# ---------------------------------------------------------------- 유압 (H). 압력은 계기압이므로 p_atm = 0이다.

"""
    PressureReliefValveH(; set_pressure_Pa=5e6, pressure_range_Pa=5e5, maximum_area_m2=1e-4,
        leakage_area_m2=1e-12, smoothing_factor=0, discharge_coefficient=0.7, laminar_spec=:pressure_ratio, ...)

릴리프 밸브 (H). 제어 압력 p_A − p_B, 면적은 `relief_valve`, 유량은 `hydraulic_valve_flow_at`이다.
기본값은 Simscape 블록 매개변수표를 따른다.
"""
function PressureReliefValveH(; set_pressure_Pa=5e6, pressure_range_Pa=5e5, maximum_area_m2=1e-4,
        leakage_area_m2=1e-12, keywords...)
    return relief_valve(:H; set_pressure_Pa, pressure_range_Pa, maximum_area_m2, leakage_area_m2,
        atmospheric_pressure_Pa=0, smoothing_factor=0, keywords...)
end

"""
    CheckValveH(; cracking_pressure_Pa=3e4, maximum_opening_pressure_Pa=1.2e5, maximum_area_m2=1e-4,
        leakage_area_m2=1e-12, smoothing_factor=0, discharge_coefficient=0.7, laminar_spec=:pressure_ratio, ...)

체크 밸브 (H). 제어 압력 p_A − p_B, 면적은 `check_valve`다.
"""
function CheckValveH(; cracking_pressure_Pa=3e4, maximum_opening_pressure_Pa=1.2e5, maximum_area_m2=1e-4,
        leakage_area_m2=1e-12, keywords...)
    return check_valve(:H; cracking_pressure_Pa, maximum_opening_pressure_Pa, maximum_area_m2, leakage_area_m2,
        atmospheric_pressure_Pa=0, smoothing_factor=0, keywords...)
end

"""
    PressureReducingValveH(; set_pressure_Pa=3e6, pressure_range_Pa=1.5e5, maximum_area_m2=1e-4,
        leakage_area_m2=1e-12, smoothing_factor=0, discharge_coefficient=0.7, laminar_spec=:pressure_ratio, ...)

감압 밸브 (H). 제어 압력 p_B (계기압), 면적은 `reducing_valve`다.
"""
function PressureReducingValveH(; set_pressure_Pa=3e6, pressure_range_Pa=1.5e5, maximum_area_m2=1e-4,
        leakage_area_m2=1e-12, keywords...)
    return reducing_valve(:H; set_pressure_Pa, pressure_range_Pa, maximum_area_m2, leakage_area_m2,
        atmospheric_pressure_Pa=0, smoothing_factor=0, keywords...)
end

"""
    PressureCompensatorH(; valve_specification=:normally_open, set_pressure_Pa=3e6, pressure_range_Pa=1.5e5,
        maximum_area_m2=1e-4, leakage_area_m2=1e-12, smoothing_factor=0, discharge_coefficient=0.7,
        laminar_spec=:pressure_ratio, ...)

압력 보상기 (H), 포트 (A, B, X, Y). 제어 압력 p_X − p_Y, 면적은 `compensator_valve`다.
"""
function PressureCompensatorH(; set_pressure_Pa=3e6, pressure_range_Pa=1.5e5, maximum_area_m2=1e-4,
        leakage_area_m2=1e-12, keywords...)
    return compensator_valve(:H; set_pressure_Pa, pressure_range_Pa, maximum_area_m2, leakage_area_m2,
        atmospheric_pressure_Pa=0, smoothing_factor=0, keywords...)
end

# ---------------------------------------------------------------- 기체 (G), 열 액체 (TL), 습공기 (MA), 2상 (2P)

"""
    PressureReliefValveG(; keywords...)

릴리프 밸브 (G). 키워드는 `relief_valve`와 G 유량 키워드다. 유량은 `LocalRestrictionG`다.
"""
PressureReliefValveG(; keywords...) = relief_valve(LocalRestrictionG; keywords...)

"""
    CheckValveG(; keywords...)

체크 밸브 (G). 키워드는 `check_valve`와 G 유량 키워드다.
"""
CheckValveG(; keywords...) = check_valve(LocalRestrictionG; keywords...)

"""
    PressureReducingValveG(; keywords...)

감압 밸브 (G). 키워드는 `reducing_valve`와 G 유량 키워드다.
"""
PressureReducingValveG(; keywords...) = reducing_valve(LocalRestrictionG; keywords...)

"""
    PressureReliefValveTL(; keywords...)

릴리프 밸브 (TL). 키워드는 `relief_valve`와 TL 유량 키워드다. 유량은 `LocalRestrictionTL`다.
"""
PressureReliefValveTL(; keywords...) = relief_valve(LocalRestrictionTL; keywords...)

"""
    CheckValveTL(; keywords...)

체크 밸브 (TL). 키워드는 `check_valve`와 TL 유량 키워드다.
"""
CheckValveTL(; keywords...) = check_valve(LocalRestrictionTL; keywords...)

"""
    PressureReducingValveTL(; keywords...)

감압 밸브 (TL). 키워드는 `reducing_valve`와 TL 유량 키워드다.
"""
PressureReducingValveTL(; keywords...) = reducing_valve(LocalRestrictionTL; keywords...)

"""
    PressureCompensatorValveTL(; keywords...)

압력 보상 밸브 (TL), 포트 (A, B, X, Y). 키워드는 `compensator_valve`와 TL 유량 키워드다.
"""
PressureCompensatorValveTL(; keywords...) = compensator_valve(LocalRestrictionTL; keywords...)

"""
    PressureReliefValveMA(; keywords...)

릴리프 밸브 (MA). 키워드는 `relief_valve`와 MA 유량 키워드다. 유량은 `LocalRestrictionMA`다.
"""
PressureReliefValveMA(; keywords...) = relief_valve(LocalRestrictionMA; keywords...)

"""
    CheckValveMA(; keywords...)

체크 밸브 (MA). 키워드는 `check_valve`와 MA 유량 키워드다.
"""
CheckValveMA(; keywords...) = check_valve(LocalRestrictionMA; keywords...)

"""
    PressureReducingValveMA(; keywords...)

감압 밸브 (MA). 키워드는 `reducing_valve`와 MA 유량 키워드다.
"""
PressureReducingValveMA(; keywords...) = reducing_valve(LocalRestrictionMA; keywords...)

"""
    PressureCompensatorValveMA(; keywords...)

압력 보상 밸브 (MA), 포트 (A, B, X, Y). 키워드는 `compensator_valve`와 MA 유량 키워드다.
"""
PressureCompensatorValveMA(; keywords...) = compensator_valve(LocalRestrictionMA; keywords...)

"""
    PressureReliefValve2P(; pressure_recovery=false, keywords...)

릴리프 밸브 (2P). 키워드는 `relief_valve`와 2P 유량 키워드다. 유량은 `two_phase_valve_flow`다.
"""
PressureReliefValve2P(; pressure_recovery=false, keywords...) =
    relief_valve(LocalRestriction2P; pressure_recovery, keywords...)

"""
    CheckValve2P(; pressure_recovery=false, keywords...)

체크 밸브 (2P). 키워드는 `check_valve`와 2P 유량 키워드다.
"""
CheckValve2P(; pressure_recovery=false, keywords...) =
    check_valve(LocalRestriction2P; pressure_recovery, keywords...)

"""
    PressureReducingValve2P(; pressure_recovery=false, keywords...)

감압 밸브 (2P). 키워드는 `reducing_valve`와 2P 유량 키워드다.
"""
PressureReducingValve2P(; pressure_recovery=false, keywords...) =
    reducing_valve(LocalRestriction2P; pressure_recovery, keywords...)
