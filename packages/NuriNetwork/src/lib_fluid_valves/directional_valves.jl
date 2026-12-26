# 방향 제어 밸브 블록: 스풀 밸브 틀 (`SpoolValveIL`, `SpoolValveH`)에 블록마다 포트와 경로를 정해 준다.
# 4방향 밸브의 포트 순서는 (P, A, B, T), 3방향은 (P, A, T), 2방향은 (A, B)다.
# 4방향 경로: P→A (h₀_PA + u), P→B (h₀_PB − u), A→T (h₀_AT − u), B→T (h₀_BT + u).

"""
    four_way_paths(offsets)

4방향 밸브의 경로 네 개를 만든다. offsets = (h₀_PA, h₀_PB, h₀_AT, h₀_BT) [m].
"""
function four_way_paths(offsets)
    port_p = 1
    port_a = 2
    port_b = 3
    port_t = 4
    return [
        ValvePath(port_p, port_a, offsets[1], 1.0),
        ValvePath(port_p, port_b, offsets[2], -1.0),
        ValvePath(port_a, port_t, offsets[3], -1.0),
        ValvePath(port_b, port_t, offsets[4], 1.0),
    ]
end

"""
    liquid_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, smoothing_factor,
        parameterization, opening_table_m, area_table_m2)

IL 방향 밸브의 경로 면적 규칙. `parameterization`은 `:linear` (매끈한 선형) 또는 `:area_table`이다.
"""
function liquid_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, smoothing_factor, parameterization,
        opening_table_m, area_table_m2)
    parameterization = liquid_choice(parameterization, :parameterization, (:linear, :area_table))
    area_model = parameterization === :linear ? :smoothed : :table
    return PathArea(; area_model, maximum_opening_m, maximum_area_m2, leakage_area_m2, smoothing_factor,
        opening_table_m, area_table_m2)
end

"""
    TwoWayDirectionalValveIL(; spool_offset_m=0, maximum_opening_m=5e-3, maximum_area_m2=1e-5,
        leakage_area_m2=1e-10, smoothing_factor=0.01, parameterization=:linear, opening_table_m=[0, 5e-3],
        area_table_m2=[1e-10, 1e-5], discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf,
        pressure_recovery=false)

2방향 밸브 (IL), 포트 (A, B). 경로 A→B의 열림 h = h₀ + u다 (h₀ = spool_offset_m).
"""
function TwoWayDirectionalValveIL(; spool_offset_m=0, maximum_opening_m=5e-3, maximum_area_m2=1e-5,
        leakage_area_m2=1e-10, smoothing_factor=0.01, parameterization=:linear, opening_table_m=[0, 5e-3],
        area_table_m2=[1e-10, 1e-5], discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf,
        pressure_recovery=false)
    area = liquid_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, smoothing_factor,
        parameterization, opening_table_m, area_table_m2)
    offset_m = valve_parameter(spool_offset_m, :spool_offset_m)
    return SpoolValveIL([ValvePath(1, 2, offset_m, 1.0)], 2; area, discharge_coefficient, critical_reynolds,
        port_area_m2, pressure_recovery)
end

"""
    ThreeWayDirectionalValveIL(; offset_PA_m=0, offset_AT_m=0, keywords...)

3방향 밸브 (IL), 포트 (P, A, T). 경로 P→A (h₀_PA + u), A→T (h₀_AT − u). 나머지 키워드는 2방향 밸브와 같다.
"""
function ThreeWayDirectionalValveIL(; offset_PA_m=0, offset_AT_m=0, maximum_opening_m=5e-3, maximum_area_m2=1e-5,
        leakage_area_m2=1e-10, smoothing_factor=0.01, parameterization=:linear, opening_table_m=[0, 5e-3],
        area_table_m2=[1e-10, 1e-5], discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf,
        pressure_recovery=false)
    area = liquid_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, smoothing_factor,
        parameterization, opening_table_m, area_table_m2)
    paths = [
        ValvePath(1, 2, valve_parameter(offset_PA_m, :offset_PA_m), 1.0),
        ValvePath(2, 3, valve_parameter(offset_AT_m, :offset_AT_m), -1.0),
    ]
    return SpoolValveIL(paths, 3; area, discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery)
end

"""
    FourWayThreePositionValveIL(; offset_PA_m=0, offset_PB_m=0, offset_AT_m=0, offset_BT_m=0, keywords...)

4방향 3위치 밸브 (IL), 포트 (P, A, B, T). 가운데 위치 (u = 0)에서 열림은 각 경로의 h₀다
(음수는 겹침 = 닫힘, 양수는 미리 열림).
"""
function FourWayThreePositionValveIL(; offset_PA_m=0, offset_PB_m=0, offset_AT_m=0, offset_BT_m=0,
        maximum_opening_m=5e-3, maximum_area_m2=1e-5, leakage_area_m2=1e-10, smoothing_factor=0.01,
        parameterization=:linear, opening_table_m=[0, 5e-3], area_table_m2=[1e-10, 1e-5], discharge_coefficient=0.64,
        critical_reynolds=150, port_area_m2=Inf, pressure_recovery=false)
    area = liquid_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, smoothing_factor,
        parameterization, opening_table_m, area_table_m2)
    offsets = (valve_parameter(offset_PA_m, :offset_PA_m), valve_parameter(offset_PB_m, :offset_PB_m),
        valve_parameter(offset_AT_m, :offset_AT_m), valve_parameter(offset_BT_m, :offset_BT_m))
    return SpoolValveIL(four_way_paths(offsets), 4; area, discharge_coefficient, critical_reynolds, port_area_m2,
        pressure_recovery)
end

"""
    FourWayTwoPositionValveIL(; maximum_opening_m=5e-3, offset_PA_m=0, offset_BT_m=0, offset_PB_m=maximum_opening_m,
        offset_AT_m=maximum_opening_m, keywords...)

4방향 2위치 밸브 (IL). 스풀은 u = 0 (P→B, A→T 열림)과 u = h_max (P→A, B→T 열림) 사이를 움직인다.
기본 h₀는 u = 0에서 P→B, A→T가 완전히 열리도록 h_max다.
"""
function FourWayTwoPositionValveIL(; maximum_opening_m=5e-3, offset_PA_m=0, offset_BT_m=0,
        offset_PB_m=maximum_opening_m, offset_AT_m=maximum_opening_m, keywords...)
    return FourWayThreePositionValveIL(; maximum_opening_m, offset_PA_m, offset_PB_m, offset_AT_m, offset_BT_m,
        keywords...)
end

"""
    MWayNPositionValveIL(; paths=[(1, 2, 0.0, 1.0)], port_count=2, keywords...)

M포트 N위치 밸브 (IL). 사용자가 경로 (포트 from, 포트 to, h₀ [m], 방향 ±1)를 직접 준다.
위치 사이의 연결 바뀜은 경로의 h₀와 방향으로 나타낸다. 나머지 키워드는 2방향 밸브와 같다.
"""
function MWayNPositionValveIL(; paths=[(1, 2, 0.0, 1.0)], port_count=2, maximum_opening_m=5e-3,
        maximum_area_m2=1e-5, leakage_area_m2=1e-10, smoothing_factor=0.01, parameterization=:linear,
        opening_table_m=[0, 5e-3], area_table_m2=[1e-10, 1e-5], discharge_coefficient=0.64, critical_reynolds=150,
        port_area_m2=Inf, pressure_recovery=false)
    if !isa(port_count, Integer) || port_count < 2
        throw(ArgumentError("port_count must be an integer of at least 2"))
    end
    valve_paths = ValvePath[]
    for (port_from, port_to, offset_m, direction) in paths
        if direction != 1 && direction != -1
            throw(ArgumentError("path direction must be 1 or -1"))
        end
        push!(valve_paths, ValvePath(Int(port_from), Int(port_to), valve_parameter(offset_m, :offset_m), direction))
    end
    area = liquid_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, smoothing_factor,
        parameterization, opening_table_m, area_table_m2)
    return SpoolValveIL(valve_paths, port_count; area, discharge_coefficient, critical_reynolds, port_area_m2,
        pressure_recovery)
end

"""
    SolenoidValveIL(; opening_switching_time_s=0.05, closing_switching_time_s=0.1, maximum_area_m2=1e-5,
        leakage_area_m2=1e-10, normally_open=false, discharge_coefficient=0.64, critical_reynolds=150,
        port_area_m2=Inf, pressure_recovery=false, initial_opening=0)

전자 밸브 (IL), 포트 (A, B). 입력 c는 명령 (c > 0.5이면 켜짐)이다. 면적 S = S_leak + λ (S_max − S_leak)이고
정규화 열림 λ (상태)는 Simscape 문서의 식을 따른다.

- 열림: λ = 1 + (x² − 8x)/7, x = exp(−(t − t₀)/τ_o), τ_o = −t_open/ln(4 − √15.3). 처음에는 천천히 열리고 t_open에 0.9가 된다.
  t₀를 없앤 꼴로 푼다: x = 4 − √(9 + 7λ), dλ/dt = 2x (4 − x)/(7 τ_o).
- 닫힘: dλ/dt = −λ/τ_c, τ_c = t_close/ln 10. t_close에 0.1이 된다.

명령이 켜짐이면 열리고 꺼짐이면 닫힌다 (`normally_open`이면 반대).
검사: 전환 시간, S_max > 0, 0 < S_leak < S_max, 0 ≤ λ₀ ≤ 1.
"""
struct SolenoidValveIL <: Component
    opening_switching_time_s::Float64
    closing_switching_time_s::Float64
    maximum_area_m2::Float64
    leakage_area_m2::Float64
    normally_open::Bool
    discharge_coefficient::Float64
    critical_reynolds::Float64
    port_area_m2::Float64
    pressure_recovery::Bool
    initial_opening::Float64
    fluid::IsothermalLiquidFluid
end

function SolenoidValveIL(; opening_switching_time_s=0.05, closing_switching_time_s=0.1, maximum_area_m2=1e-5,
        leakage_area_m2=1e-10, normally_open=false, discharge_coefficient=0.64, critical_reynolds=150,
        port_area_m2=Inf, pressure_recovery=false, initial_opening=0)
    opening_switching_time_s = positive_valve_parameter(opening_switching_time_s, :opening_switching_time_s)
    closing_switching_time_s = positive_valve_parameter(closing_switching_time_s, :closing_switching_time_s)
    leakage_area_m2, maximum_area_m2 = leakage_and_maximum_area(leakage_area_m2, maximum_area_m2)
    normally_open = liquid_flag(normally_open, :normally_open)
    discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery =
        liquid_orifice_settings(discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery)
    initial_opening = valve_parameter(initial_opening, :initial_opening)
    if initial_opening < 0 || initial_opening > 1
        throw(ArgumentError("initial_opening must be in [0, 1]"))
    end
    return SolenoidValveIL(opening_switching_time_s, closing_switching_time_s, maximum_area_m2, leakage_area_m2,
        normally_open, discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery, initial_opening,
        DEFAULT_ISOTHERMAL_LIQUID)
end

with_domain_parameters(component::SolenoidValveIL, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::SolenoidValveIL) = (IsothermalLiquid, IsothermalLiquid)
component_inputs(::SolenoidValveIL) = 1
component_states(::SolenoidValveIL) = 1
initial_states(component::SolenoidValveIL) = [component.initial_opening]
is_linear(::SolenoidValveIL) = false

@inline function evaluate!(residual, jacobian, component::SolenoidValveIL, view, point, mode)
    opening = min(max(state(point, view, 1), 0.0), 1.0)
    area_m2 = component.leakage_area_m2 + opening * (component.maximum_area_m2 - component.leakage_area_m2)
    flow, slope_a, slope_b = liquid_orifice_mass_flow(component.fluid, area_m2, component.port_area_m2,
        component.discharge_coefficient, component.critical_reynolds, component.pressure_recovery,
        across(point, view, 1), across(point, view, 2))
    return evaluate_liquid_flow!(residual, jacobian, view, flow, slope_a, slope_b)
end

@inline function state_derivatives!(dx, component::SolenoidValveIL, view, point, mode)
    energized = input(point, view, 1) > 0.5
    opening = state(point, view, 1)
    if energized == component.normally_open
        dx[view.states[1]] = -opening * log(10) / component.closing_switching_time_s
        return nothing
    end
    # √(9 + 7λ) = 4 − x. 시도 단계의 λ가 조금 음수여도 근호 안은 양수다.
    root = sqrt(max(9 + 7 * opening, 1.0))
    time_constant_s = -component.opening_switching_time_s / log(4 - sqrt(15.3))
    dx[view.states[1]] = 2 * (4 - root) * root / (7 * time_constant_s)
    return nothing
end

"""
    hydraulic_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, parameterization, opening_table_m,
        area_table_m2)

유압 방향 밸브의 경로 면적 규칙. `parameterization`은 `:maximum_area` (h_max에서 자름) 또는 `:area_table`이다.
"""
function hydraulic_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, parameterization,
        opening_table_m, area_table_m2)
    parameterization = liquid_choice(parameterization, :parameterization, (:maximum_area, :area_table))
    area_model = parameterization === :maximum_area ? :clipped : :table
    return PathArea(; area_model, maximum_opening_m, maximum_area_m2, leakage_area_m2, smoothing_factor=0,
        opening_table_m, area_table_m2)
end

"""
    TwoWayDirectionalValveH(; initial_opening_m=0, opening_orientation=:positive, maximum_opening_m=5e-4,
        maximum_area_m2=5e-5, leakage_area_m2=1e-12, parameterization=:maximum_area, opening_table_m=[0, 5e-4],
        area_table_m2=[1e-12, 5e-5], discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)

유압 2방향 밸브, 포트 (A, B). 열림 h = x₀ + o u.
"""
function TwoWayDirectionalValveH(; initial_opening_m=0, opening_orientation=:positive, maximum_opening_m=5e-4,
        maximum_area_m2=5e-5, leakage_area_m2=1e-12, parameterization=:maximum_area, opening_table_m=[0, 5e-4],
        area_table_m2=[1e-12, 5e-5], discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)
    area = hydraulic_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, parameterization,
        opening_table_m, area_table_m2)
    direction = orientation_sign(opening_orientation)
    path = ValvePath(1, 2, valve_parameter(initial_opening_m, :initial_opening_m), direction)
    return SpoolValveH([path], 2; area, discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
end

"""
    ThreeWayDirectionalValveH(; initial_opening_PA_m=0, initial_opening_AT_m=0, keywords...)

유압 3방향 밸브, 포트 (P, A, T). 경로 P→A (x₀_PA + u), A→T (x₀_AT − u).
"""
function ThreeWayDirectionalValveH(; initial_opening_PA_m=0, initial_opening_AT_m=0, maximum_opening_m=5e-4,
        maximum_area_m2=5e-5, leakage_area_m2=1e-12, parameterization=:maximum_area, opening_table_m=[0, 5e-4],
        area_table_m2=[1e-12, 5e-5], discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)
    area = hydraulic_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, parameterization,
        opening_table_m, area_table_m2)
    paths = [
        ValvePath(1, 2, valve_parameter(initial_opening_PA_m, :initial_opening_PA_m), 1.0),
        ValvePath(2, 3, valve_parameter(initial_opening_AT_m, :initial_opening_AT_m), -1.0),
    ]
    return SpoolValveH(paths, 3; area, discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
end

"""
    FourWayDirectionalValveH(; initial_opening_PA_m=0, initial_opening_PB_m=0, initial_opening_AT_m=0,
        initial_opening_BT_m=0, keywords...)

유압 4방향 밸브, 포트 (P, A, B, T). 경로는 `four_way_paths`다.
"""
function FourWayDirectionalValveH(; initial_opening_PA_m=0, initial_opening_PB_m=0, initial_opening_AT_m=0,
        initial_opening_BT_m=0, maximum_opening_m=5e-4, maximum_area_m2=5e-5, leakage_area_m2=1e-12,
        parameterization=:maximum_area, opening_table_m=[0, 5e-4], area_table_m2=[1e-12, 5e-5],
        discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)
    area = hydraulic_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, parameterization,
        opening_table_m, area_table_m2)
    offsets = (valve_parameter(initial_opening_PA_m, :initial_opening_PA_m),
        valve_parameter(initial_opening_PB_m, :initial_opening_PB_m),
        valve_parameter(initial_opening_AT_m, :initial_opening_AT_m),
        valve_parameter(initial_opening_BT_m, :initial_opening_BT_m))
    return SpoolValveH(four_way_paths(offsets), 4; area, discharge_coefficient, laminar_spec, laminar_pressure_ratio,
        critical_reynolds)
end

# 4-Way Directional Valve A~K의 유로 (PC Simscape 비교, 작업 175). 포트 P=1, A=2, B=3, T=4.
# 항목은 (출발, 도착, 처음 열림, 방향)이다. 처음 열림 :open은 +h_max/2, :closed는 −h_max/2, :always는 늘 최대 면적이다.
# 방향 +1은 스풀이 양으로 갈 때 열린다. `series`는 안쪽 절점 T1을 거치는 직렬 우회 유로 (두 오리피스)다.
const FOUR_WAY_VARIANT_PATHS = Dict(
    :A => (direct=((1, 2, :closed, 1), (1, 3, :closed, -1), (2, 4, :closed, -1), (3, 4, :closed, 1)),
        series=((1, 4, (:open, -1), (:open, 1)),)),
    :B => (direct=((1, 2, :always, 0), (1, 3, :open, 1), (3, 4, :open, -1)),
        series=((2, 4, (:open, 1), (:open, -1)),)),
    :C => (direct=((1, 3, :always, 0), (1, 2, :open, -1), (2, 4, :open, 1)),
        series=((3, 4, (:open, 1), (:open, -1)),)),
    :D => (direct=((1, 2, :closed, 1), (1, 2, :closed, -1), (1, 3, :closed, 1), (3, 4, :closed, -1)), series=()),
    :E => (direct=((1, 2, :closed, -1), (2, 4, :closed, 1), (1, 3, :closed, -1), (1, 3, :closed, 1)), series=()),
    :F => (direct=((1, 2, :closed, 1), (1, 2, :closed, -1), (1, 3, :closed, 1), (3, 4, :open, -1)),
        series=((2, 4, (:open, 1), (:open, -1)),)),
    :G => (direct=((1, 3, :closed, 1), (1, 3, :closed, -1), (1, 2, :closed, -1), (2, 4, :open, 1)),
        series=((3, 4, (:open, -1), (:open, 1)),)),
    :H => (direct=((1, 3, :closed, 1), (1, 3, :closed, -1), (1, 2, :closed, 1), (2, 4, :closed, -1)),
        series=((1, 4, (:open, -1), (:open, 1)),)),
    :K => (direct=((1, 2, :closed, 1), (1, 2, :closed, -1), (1, 3, :closed, -1), (3, 4, :closed, 1)),
        series=((1, 4, (:open, 1), (:open, -1)),)),
)

function four_way_variant_path(port_from, port_to, start, direction, maximum_opening_m)
    if start === :always
        return ValvePath(port_from, port_to, Inf, 0.0)
    end
    offset_m = start === :open ? maximum_opening_m / 2 : -maximum_opening_m / 2
    return ValvePath(port_from, port_to, offset_m, direction)
end

"""
    FourWayDirectionalValveVariantH(; variant=:A, maximum_opening_m=5e-4, maximum_area_m2=5e-5,
        leakage_area_m2=1e-12, parameterization=:maximum_area, opening_table_m=[0, 5e-4],
        area_table_m2=[1e-12, 5e-5], discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)

유압 4방향 밸브 A~K, 포트 (P, A, B, T). 유로는 `FOUR_WAY_VARIANT_PATHS`다: 처음 열림은 ±h_max/2,
"늘 열림" 유로는 최대 면적, 우회 유로는 안쪽 절점 T1을 거치는 직렬 오리피스 두 개다 (PC Simscape 비교, 작업 175).
"""
function FourWayDirectionalValveVariantH(; variant=:A, maximum_opening_m=5e-4, maximum_area_m2=5e-5,
        leakage_area_m2=1e-12, parameterization=:maximum_area, opening_table_m=[0, 5e-4],
        area_table_m2=[1e-12, 5e-5], discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)
    variant = liquid_choice(variant, :variant, Tuple(sort(collect(keys(FOUR_WAY_VARIANT_PATHS)))))
    maximum_opening_m = positive_valve_parameter(maximum_opening_m, :maximum_opening_m)
    area = hydraulic_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, parameterization,
        opening_table_m, area_table_m2)
    table = FOUR_WAY_VARIANT_PATHS[variant]
    paths = [four_way_variant_path(entry..., maximum_opening_m) for entry in table.direct]
    series_paths = SeriesValvePath[]
    for (port_from, port_to, first, second) in table.series
        push!(series_paths, SeriesValvePath(port_from, port_to,
            four_way_variant_path(port_from, port_to, first..., maximum_opening_m),
            four_way_variant_path(port_from, port_to, second..., maximum_opening_m)))
    end
    return SpoolValveH(paths, 4; area, discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds,
        series_paths)
end

"""
    IdealFourWayValveH(maximum_opening_m, maximum_area_m2, leakage_area_m2, discharge_coefficient, fluid)

유압 이상 4방향 밸브, 포트 (P, A, B, T), 입력 x [m]. 부하 유량은 공급 압력 p_s = p_P − p_T와
부하 압력 p_L = p_A − p_B로만 정해진다 (PC Simscape 비교, 작업 175):

    Δ = p_s − s p_L,  q_L = s C_d S(x) √(|Δ|/ρ) sign Δ,  s = sign x (x = 0이면 +1)
    S(x) = S_leak + S_max clamp(|x|/h_max, 0, 1)

x > 0이면 P→A, B→T로, x < 0이면 P→B, A→T로 흐른다. 층류 구간은 없다.
"""
struct IdealFourWayValveH <: Component
    maximum_opening_m::Float64
    maximum_area_m2::Float64
    leakage_area_m2::Float64
    discharge_coefficient::Float64
    fluid::HydraulicFluid
end

with_domain_parameters(component::IdealFourWayValveH, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::IdealFourWayValveH) = ntuple(_ -> Hydraulic, 4)
component_inputs(::IdealFourWayValveH) = 1
is_linear(::IdealFourWayValveH) = false

@inline function evaluate!(residual, jacobian, component::IdealFourWayValveH, view, point, mode)
    position_m = input(point, view, 1)
    side = position_m < 0 ? -1.0 : 1.0
    fraction = min(abs(position_m) / component.maximum_opening_m, 1.0)
    area_m2 = component.leakage_area_m2 + component.maximum_area_m2 * fraction
    pressures = (across(point, view, 1), across(point, view, 2), across(point, view, 3), across(point, view, 4))
    difference_Pa = pressures[1] - pressures[4] - side * (pressures[2] - pressures[3])
    density = component.fluid.density_kg_m3
    gain = side * component.discharge_coefficient * area_m2
    flow = gain * sqrt(abs(difference_Pa) / density) * sign(difference_Pa)
    # ∂q/∂Δ = s C_d S / (2 √(ρ |Δ|)). Δ = 0 근처에서는 기울기만 1 Pa로 막는다.
    slope = gain / (2 * sqrt(density * max(abs(difference_Pa), 1.0)))
    difference_slopes = (1.0, -side, side, -1.0)
    port_signs = (side, -1.0, 1.0, -side)
    for row in 1:4
        add_flow!(residual, view, row, port_signs[row] * flow)
        node_row = port_node(view, row)
        for column in 1:4
            add_jacobian!(jacobian, node_row, port_node(view, column),
                port_signs[row] * slope * difference_slopes[column])
        end
    end
    return nothing
end

"""
    FourWayIdealValveH(; maximum_opening_m=5e-4, maximum_area_m2=5e-5, leakage_area_m2=1e-12,
        discharge_coefficient=0.7)

유압 이상 4방향 밸브 (`IdealFourWayValveH`), 포트 (P, A, B, T).
"""
function FourWayIdealValveH(; maximum_opening_m=5e-4, maximum_area_m2=5e-5, leakage_area_m2=1e-12,
        discharge_coefficient=0.7)
    leakage_area_m2, maximum_area_m2 = leakage_and_maximum_area(leakage_area_m2, maximum_area_m2)
    return IdealFourWayValveH(positive_valve_parameter(maximum_opening_m, :maximum_opening_m), maximum_area_m2,
        leakage_area_m2, positive_valve_parameter(discharge_coefficient, :discharge_coefficient),
        DEFAULT_HYDRAULIC_FLUID)
end

"""
    SixWayDirectionalValveAH(; initial_opening_bypass_m=5e-4, keywords...)

유압 6방향 밸브 A, 포트 (P, A, B, T, C, D). 4방향 경로 네 개와 C→D 우회 유로다.
우회 유로는 직렬 오리피스 둘 (열림 x₀ − u, x₀ + u)이다 (PC Simscape 비교, 작업 175).
"""
function SixWayDirectionalValveAH(; initial_opening_PA_m=0, initial_opening_PB_m=0, initial_opening_AT_m=0,
        initial_opening_BT_m=0, initial_opening_bypass_m=5e-4, maximum_opening_m=5e-4, maximum_area_m2=5e-5,
        leakage_area_m2=1e-12, parameterization=:maximum_area, opening_table_m=[0, 5e-4],
        area_table_m2=[1e-12, 5e-5], discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)
    area = hydraulic_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, parameterization,
        opening_table_m, area_table_m2)
    offsets = (valve_parameter(initial_opening_PA_m, :initial_opening_PA_m),
        valve_parameter(initial_opening_PB_m, :initial_opening_PB_m),
        valve_parameter(initial_opening_AT_m, :initial_opening_AT_m),
        valve_parameter(initial_opening_BT_m, :initial_opening_BT_m))
    paths = four_way_paths(offsets)
    bypass_m = valve_parameter(initial_opening_bypass_m, :initial_opening_bypass_m)
    # 우회 유로는 직렬 오리피스 둘이고 처음 열림은 같고 방향이 반대다 (PC Simscape 비교, 작업 175).
    series_paths = [SeriesValvePath(5, 6, ValvePath(5, 6, bypass_m, -1.0), ValvePath(5, 6, bypass_m, 1.0))]
    return SpoolValveH(paths, 6; area, discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds,
        series_paths)
end
