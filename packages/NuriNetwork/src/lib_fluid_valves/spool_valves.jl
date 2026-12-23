# 스풀형 방향 밸브의 공통 틀: 포트 여러 개, 흐름 경로 여러 개, 경로마다 열림 h = h₀ + s u.
# 경로의 면적 규칙은 `PathArea`, 압력-유량 식은 등온 액체 (IL) 또는 유압 (H) 오리피스 식이다.

"""
    ValvePath(port_from, port_to, offset_m, direction; symmetric=false)

밸브 안 흐름 경로 하나. 포트 `port_from`에서 `port_to`로 흐르는 유량이 양이다.
열림은 h = h₀ + s u (s = direction = ±1)이고, `symmetric`이면 h = h₀ − |u| (가운데 우회 경로)다.
"""
struct ValvePath
    port_from::Int
    port_to::Int
    offset_m::Float64
    direction::Float64
    symmetric::Bool
end

ValvePath(port_from, port_to, offset_m, direction; symmetric=false) =
    ValvePath(port_from, port_to, Float64(offset_m), Float64(direction), symmetric)

"""
    SeriesValvePath(port_from, port_to, first, second)

포트 `port_from`에서 안쪽 절점 T1을 거쳐 `port_to`로 가는 직렬 오리피스 두 개 (우회 유로).
`first`와 `second`는 `ValvePath`이고 열림만 쓴다 (포트 번호는 무시한다). T1 압력은 부품 안에서 푼다.
"""
struct SeriesValvePath
    port_from::Int
    port_to::Int
    first::ValvePath
    second::ValvePath
end

"""
    path_opening(path, position_m)

조절 부재 위치 u [m]에서 경로의 열림 h [m]를 반환한다.
"""
function path_opening(path::ValvePath, position_m)
    if path.symmetric
        return path.offset_m - abs(position_m)
    end
    return path.offset_m + path.direction * position_m
end

"""
    PathArea(; area_model=:smoothed, maximum_opening_m=5e-3, maximum_area_m2=1e-5, leakage_area_m2=1e-10,
        smoothing_factor=0.01, opening_table_m=[0, 5e-3], area_table_m2=[1e-10, 1e-5])

경로 열림 h [m]에서 면적 S [m²]를 정하는 규칙이다.

- `:smoothed` (Simscape Fluids IL·TL·G·MA·2P): S = S_leak + λ_s (S_max − S_leak), λ = h/h_max (`linear_opening_area`).
- `:clipped` (Fluids (Hydraulics)): S = S_leak + S_max clamp(h, 0, h_max)/h_max.
- `:table`: S = max(T(h), S_leak) (표 밖은 끝값).

검사: h_max, S_max > 0, 0 < S_leak < S_max, 0 ≤ f ≤ 1, 표 격자점 증가.
"""
struct PathArea
    area_model::Symbol
    maximum_opening_m::Float64
    maximum_area_m2::Float64
    leakage_area_m2::Float64
    smoothing_factor::Float64
    opening_table_m::Vector{Float64}
    area_table_m2::Vector{Float64}
end

function PathArea(; area_model=:smoothed, maximum_opening_m=5e-3, maximum_area_m2=1e-5, leakage_area_m2=1e-10,
        smoothing_factor=0.01, opening_table_m=[0, 5e-3], area_table_m2=[1e-10, 1e-5])
    area_model = liquid_choice(area_model, :area_model, (:smoothed, :clipped, :table))
    maximum_opening_m = positive_valve_parameter(maximum_opening_m, :maximum_opening_m)
    leakage_area_m2, maximum_area_m2 = leakage_and_maximum_area(leakage_area_m2, maximum_area_m2)
    smoothing_factor = smoothing_parameter(smoothing_factor)
    openings_m = Float64[0.0, 1.0]
    areas_m2 = Float64[leakage_area_m2, maximum_area_m2]
    if area_model === :table
        openings_m, areas_m2 = valve_table(opening_table_m, area_table_m2, :area_table_m2)
    end
    return PathArea(area_model, maximum_opening_m, maximum_area_m2, leakage_area_m2, smoothing_factor, openings_m,
        areas_m2)
end

"""
    path_area(rule, opening_m)

열림 h [m]에서 경로 면적 S [m²]를 반환한다.
"""
function path_area(rule::PathArea, opening_m)
    if rule.area_model === :table
        area_m2, _ = table_value(rule.opening_table_m, rule.area_table_m2, opening_m, :nearest)
        return max(area_m2, rule.leakage_area_m2)
    end
    if rule.area_model === :clipped
        clipped_m = min(max(opening_m, 0.0), rule.maximum_opening_m)
        return rule.leakage_area_m2 + rule.maximum_area_m2 * clipped_m / rule.maximum_opening_m
    end
    return linear_opening_area(opening_m, rule.maximum_opening_m, rule.maximum_area_m2, rule.leakage_area_m2,
        rule.smoothing_factor)
end

"""
    SpoolValveIL(paths, port_count; area=PathArea(), discharge_coefficient=0.64, critical_reynolds=150,
        port_area_m2=Inf, pressure_recovery=false)

등온 액체 스풀 밸브. 입력 u [m]는 스풀 위치다. 경로마다 S = path_area(h)로 `liquid_orifice_mass_flow`를 더한다.
"""
struct SpoolValveIL <: Component
    paths::Vector{ValvePath}
    port_count::Int
    area::PathArea
    discharge_coefficient::Float64
    critical_reynolds::Float64
    port_area_m2::Float64
    pressure_recovery::Bool
    fluid::IsothermalLiquidFluid
end

"""
    checked_valve_paths(paths, port_count)

경로의 포트 번호가 1…port_count 안에 있고 서로 다른지 검사한다.
"""
function checked_valve_paths(paths, port_count)
    checked = ValvePath[]
    for path in paths
        if path.port_from < 1 || path.port_from > port_count || path.port_to < 1 || path.port_to > port_count
            throw(ArgumentError("valve path ports must be between 1 and $port_count"))
        end
        if path.port_from == path.port_to
            throw(ArgumentError("valve path must join two different ports"))
        end
        push!(checked, path)
    end
    if isempty(checked)
        throw(ArgumentError("valve needs at least one path"))
    end
    return checked
end

function SpoolValveIL(paths, port_count; area=PathArea(), discharge_coefficient=0.64, critical_reynolds=150,
        port_area_m2=Inf, pressure_recovery=false)
    paths = checked_valve_paths(paths, port_count)
    discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery =
        liquid_orifice_settings(discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery)
    if area.maximum_area_m2 >= port_area_m2
        throw(ArgumentError("maximum_area_m2 must be less than port_area_m2"))
    end
    return SpoolValveIL(paths, port_count, area, discharge_coefficient, critical_reynolds, port_area_m2,
        pressure_recovery, DEFAULT_ISOTHERMAL_LIQUID)
end

with_domain_parameters(component::SpoolValveIL, port_parameters) = replace_valve_fluid(component, port_parameters[1])
port_domains(component::SpoolValveIL) = ntuple(_ -> IsothermalLiquid, component.port_count)
component_inputs(::SpoolValveIL) = 1
is_linear(::SpoolValveIL) = false

"""
    evaluate_spool_paths!(residual, jacobian, component, view, point, position_m)

밸브의 모든 경로 유량을 위치 u [m]에서 더한다.
"""
function evaluate_spool_paths!(residual, jacobian, component::SpoolValveIL, view, point, position_m)
    for path in component.paths
        area_m2 = path_area(component.area, path_opening(path, position_m))
        flow, slope_from, slope_to = liquid_orifice_mass_flow(component.fluid, area_m2, component.port_area_m2,
            component.discharge_coefficient, component.critical_reynolds, component.pressure_recovery,
            across(point, view, path.port_from), across(point, view, path.port_to))
        add_path_flow!(residual, jacobian, view, path.port_from, path.port_to, flow, slope_from, slope_to)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::SpoolValveIL, view, point, mode)
    return evaluate_spool_paths!(residual, jacobian, component, view, point, input(point, view, 1))
end

"""
    SpoolValveH(paths, port_count; area=PathArea(; area_model=:clipped), discharge_coefficient=0.7,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=12)

유압 스풀 밸브. 입력 u [m]는 스풀 변위다. 경로마다 S = path_area(h)로 `hydraulic_orifice_flow`를 더한다.
"""
struct SpoolValveH <: Component
    paths::Vector{ValvePath}
    port_count::Int
    area::PathArea
    discharge_coefficient::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    series_paths::Vector{SeriesValvePath}
    fluid::HydraulicFluid
end

function SpoolValveH(paths, port_count; area=PathArea(; area_model=:clipped), discharge_coefficient=0.7,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=12,
        series_paths=SeriesValvePath[])
    paths = checked_valve_paths(paths, port_count)
    series = SeriesValvePath[]
    for path in series_paths
        checked_valve_paths([ValvePath(path.port_from, path.port_to, 0.0, 1.0)], port_count)
        push!(series, path)
    end
    discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds =
        hydraulic_orifice_settings(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return SpoolValveH(paths, port_count, area, discharge_coefficient, laminar_spec, laminar_pressure_ratio,
        critical_reynolds, series, DEFAULT_HYDRAULIC_FLUID)
end

function spool_orifice_flow(component::SpoolValveH, area_m2, pressure_from, pressure_to)
    return hydraulic_orifice_flow(component.fluid, area_m2, component.discharge_coefficient, component.laminar_spec,
        component.laminar_pressure_ratio, component.critical_reynolds, pressure_from, pressure_to)
end

"""
    series_path_flow(component, first_area_m2, second_area_m2, pressure_from, pressure_to)

직렬 오리피스 두 개의 유량 q와 (∂q/∂p_from, ∂q/∂p_to)다. 가운데 압력 p_M은 g(p_M) = q₁(p_from, p_M) − q₂(p_M, p_to) = 0을
두 포트 압력 사이에서 Newton과 이분법으로 푼다 (g는 p_M에 감소). 기울기는 음함수 정리로 구한다.
"""
function series_path_flow(component::SpoolValveH, first_area_m2, second_area_m2, pressure_from, pressure_to)
    # g(p_from) ≤ 0, g(p_to) ≥ 0이다.
    negative_end = pressure_from
    positive_end = pressure_to
    pressure_m = (pressure_from + pressure_to) / 2
    tolerance_Pa = 1e-13 * max(abs(pressure_from), abs(pressure_to), 1.0)
    for _ in 1:200
        first, _, first_m = spool_orifice_flow(component, first_area_m2, pressure_from, pressure_m)
        second, second_m, _ = spool_orifice_flow(component, second_area_m2, pressure_m, pressure_to)
        balance = first - second
        if balance == 0
            break
        end
        if balance > 0
            positive_end = pressure_m
        else
            negative_end = pressure_m
        end
        if abs(positive_end - negative_end) <= tolerance_Pa
            break
        end
        next_m = pressure_m - balance / (first_m - second_m)
        lower = min(positive_end, negative_end)
        upper = max(positive_end, negative_end)
        if isfinite(next_m) && lower < next_m < upper
            if abs(next_m - pressure_m) <= tolerance_Pa
                pressure_m = next_m
                break
            end
            pressure_m = next_m
        else
            pressure_m = (positive_end + negative_end) / 2
        end
    end
    first, first_from, first_m = spool_orifice_flow(component, first_area_m2, pressure_from, pressure_m)
    _, second_m, second_to = spool_orifice_flow(component, second_area_m2, pressure_m, pressure_to)
    balance_m = first_m - second_m
    if balance_m == 0
        return first, 0.0, 0.0
    end
    middle_from = -first_from / balance_m
    middle_to = second_to / balance_m
    return first, first_from + first_m * middle_from, first_m * middle_to
end

with_domain_parameters(component::SpoolValveH, port_parameters) = replace_valve_fluid(component, port_parameters[1])
port_domains(component::SpoolValveH) = ntuple(_ -> Hydraulic, component.port_count)
component_inputs(::SpoolValveH) = 1
is_linear(::SpoolValveH) = false

@inline function evaluate!(residual, jacobian, component::SpoolValveH, view, point, mode)
    position_m = input(point, view, 1)
    for path in component.paths
        area_m2 = path_area(component.area, path_opening(path, position_m))
        flow, slope_from, slope_to = hydraulic_orifice_flow(component.fluid, area_m2,
            component.discharge_coefficient, component.laminar_spec,
            component.laminar_pressure_ratio, component.critical_reynolds, across(point, view, path.port_from),
            across(point, view, path.port_to))
        add_path_flow!(residual, jacobian, view, path.port_from, path.port_to, flow, slope_from, slope_to)
    end
    for path in component.series_paths
        first_area_m2 = path_area(component.area, path_opening(path.first, position_m))
        second_area_m2 = path_area(component.area, path_opening(path.second, position_m))
        flow, slope_from, slope_to = series_path_flow(component, first_area_m2, second_area_m2,
            across(point, view, path.port_from), across(point, view, path.port_to))
        add_path_flow!(residual, jacobian, view, path.port_from, path.port_to, flow, slope_from, slope_to)
    end
    return nothing
end
