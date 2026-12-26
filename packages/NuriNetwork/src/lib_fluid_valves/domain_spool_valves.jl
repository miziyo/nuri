# 분야별 (G, TL, MA, 2P) 방향 밸브: 경로마다 그 분야의 국부 조임 부품을 하나씩 두고 같은 스풀 위치로 면적을 정한다.
# 포트 하나는 분야의 절점 여러 개 (압력 절점과 에너지 절점, 습공기는 수증기 절점까지)로 이루어진다.
# 경로 k의 국부 조임은 (port_from의 절점들, port_to의 절점들)로 만든 하위 보기와 자기 내부 미지수 구간을 쓴다.

"""
    DomainSpoolValve(paths, port_count, area, restriction)

분야 국부 조임 `restriction` (면적 고정 틀)을 경로마다 쓰는 방향 밸브다. 입력 u [m]는 스풀 위치이고,
경로 k의 면적은 S_k = path_area(area, h_k), h_k = h₀_k + s_k u다. 내부 미지수는 경로 순서대로 국부 조임의 내부 미지수를 잇는다.
"""
struct DomainSpoolValve{R <: Component} <: Component
    paths::Vector{ValvePath}
    port_count::Int
    area::PathArea
    restriction::R
end

"""
    single_port_layout(restriction)

국부 조임의 포트 분야와 꼬리 튜플에서 포트 하나 몫 (앞쪽 절반)을 반환한다.
"""
function single_port_layout(restriction)
    domains = port_domains(restriction)
    suffixes = port_node_suffixes(restriction)
    count = length(domains) ÷ 2
    return domains[1:count], suffixes[1:count]
end

"""
    domain_restriction_template(R; port_area_m2, discharge_coefficient, laminar_pressure_ratio, critical_reynolds,
        pressure_recovery, largest_area_m2)

분야 R의 고정 면적 국부 조임 틀을 만든다 (면적은 평가할 때마다 바꾼다).
"""
function domain_restriction_template(::Type{LocalRestrictionG}; port_area_m2, discharge_coefficient,
        laminar_pressure_ratio, critical_reynolds, pressure_recovery, largest_area_m2)
    return valve_nozzle(LocalRestrictionG(; restriction_type=:fixed, restriction_area_m2=largest_area_m2,
        area_m2=port_area_m2, discharge_coefficient, laminar_pressure_ratio))
end

function domain_restriction_template(::Type{LocalRestrictionTL}; port_area_m2, discharge_coefficient,
        laminar_pressure_ratio, critical_reynolds, pressure_recovery, largest_area_m2)
    return LocalRestrictionTL(; restriction_type=:fixed, restriction_area_m2=largest_area_m2, area_m2=port_area_m2,
        discharge_coefficient, critical_reynolds, pressure_recovery)
end

function domain_restriction_template(::Type{LocalRestrictionMA}; port_area_m2, discharge_coefficient,
        laminar_pressure_ratio, critical_reynolds, pressure_recovery, largest_area_m2)
    return valve_nozzle(LocalRestrictionMA(; restriction_type=:fixed, restriction_area_m2=largest_area_m2,
        area_m2=port_area_m2, discharge_coefficient, laminar_pressure_ratio))
end

function domain_restriction_template(::Type{LocalRestriction2P}; port_area_m2, discharge_coefficient,
        laminar_pressure_ratio, critical_reynolds, pressure_recovery, largest_area_m2)
    restriction = LocalRestriction2P(; restriction_type=:fixed, restriction_area_m2=largest_area_m2,
        area_m2=port_area_m2, discharge_coefficient, laminar_pressure_ratio)
    return two_phase_valve(restriction, pressure_recovery)
end

"""
    DomainSpoolValve(R, paths, port_count; maximum_opening_m=5e-3, maximum_area_m2=1e-4, leakage_area_m2=1e-10,
        smoothing_factor=0.01, parameterization=:linear, opening_table_m=[0, 5e-3], area_table_m2=[1e-10, 1e-4],
        port_area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999, critical_reynolds=150,
        pressure_recovery=true)

분야 R (`LocalRestrictionG`, `LocalRestrictionTL`, `LocalRestrictionMA`, `LocalRestriction2P`)의 방향 밸브를 만든다.
검사: 가장 큰 경로 면적 < 포트 면적, 나머지는 `PathArea`와 국부 조임의 검사.
"""
function DomainSpoolValve(::Type{R}, paths, port_count; maximum_opening_m=5e-3, maximum_area_m2=1e-4,
        leakage_area_m2=1e-10, smoothing_factor=0.01, parameterization=:linear, opening_table_m=[0, 5e-3],
        area_table_m2=[1e-10, 1e-4], port_area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999,
        critical_reynolds=150, pressure_recovery=true) where {R}
    area = liquid_path_area(; maximum_opening_m, maximum_area_m2, leakage_area_m2, smoothing_factor,
        parameterization, opening_table_m, area_table_m2)
    largest_area_m2 = area.area_model === :table ? maximum(area.area_table_m2) : area.maximum_area_m2
    port_area_m2 = positive_valve_parameter(port_area_m2, :port_area_m2)
    if largest_area_m2 >= port_area_m2
        throw(ArgumentError("maximum valve area must be less than port_area_m2"))
    end
    restriction = domain_restriction_template(R; port_area_m2, discharge_coefficient, laminar_pressure_ratio,
        critical_reynolds, pressure_recovery, largest_area_m2)
    return DomainSpoolValve(checked_valve_paths(paths, port_count), port_count, area, restriction)
end

function with_domain_parameters(component::DomainSpoolValve, port_parameters)
    # 국부 조임 틀은 포트 두 개 몫의 물성을 받는다. 모든 포트가 같은 묶음이므로 앞쪽 두 포트 몫을 넘긴다.
    restriction_ports = length(port_domains(component.restriction))
    restriction = with_domain_parameters(component.restriction, port_parameters[1:restriction_ports])
    return DomainSpoolValve(component.paths, component.port_count, component.area, restriction)
end

function port_domains(component::DomainSpoolValve)
    domains, _ = single_port_layout(component.restriction)
    return Tuple(Iterators.flatten(ntuple(_ -> domains, component.port_count)))
end

function port_node_suffixes(component::DomainSpoolValve)
    _, suffixes = single_port_layout(component.restriction)
    return Tuple(Iterators.flatten(ntuple(_ -> suffixes, component.port_count)))
end

component_internals(component::DomainSpoolValve) = length(component.paths) * component_internals(component.restriction)
component_inputs(::DomainSpoolValve) = 1
is_linear(::DomainSpoolValve) = false

function initial_internals(component::DomainSpoolValve)
    start = initial_internals(component.restriction)
    return repeat(start, length(component.paths))
end

"""
    path_view(component, view, k)

경로 k의 국부 조임이 쓰는 하위 보기: 절점은 (port_from 절점들, port_to 절점들), 내부 미지수는 k번째 구간이다.
"""
function path_view(component::DomainSpoolValve, view, k)
    path = component.paths[k]
    width = length(port_domains(component.restriction)) ÷ 2
    from_nodes = view.nodes[(path.port_from - 1) * width + 1:path.port_from * width]
    to_nodes = view.nodes[(path.port_to - 1) * width + 1:path.port_to * width]
    count = component_internals(component.restriction)
    first_internal = first(view.internals) + (k - 1) * count
    empty = 1:0
    return LocalView(vcat(from_nodes, to_nodes), first_internal:first_internal + count - 1, empty, empty, empty, empty)
end

function limit_newton_step!(component::DomainSpoolValve, view, p, step)
    for k in eachindex(component.paths)
        limit_newton_step!(component.restriction, path_view(component, view, k), p, step)
    end
    return nothing
end

function newton_step_scale(component::DomainSpoolValve, view, p, step)
    scale = 1.0
    for k in eachindex(component.paths)
        scale = min(scale, newton_step_scale(component.restriction, path_view(component, view, k), p, step))
    end
    return scale
end

@inline function evaluate!(residual, jacobian, component::DomainSpoolValve, view, point, mode)
    position_m = input(point, view, 1)
    for k in eachindex(component.paths)
        path = component.paths[k]
        area_m2 = path_area(component.area, path_opening(path, position_m))
        restriction = fixed_area_restriction(component.restriction, area_m2)
        evaluate!(residual, jacobian, restriction, path_view(component, view, k), point, mode)
    end
    return nothing
end

# 분야별 블록 이름. 키워드는 `DomainSpoolValve`의 면적·유량 키워드와 경로 h₀ (offset_*_m)다.

"""
    domain_two_way_valve(R; spool_offset_m=0, keywords...)

분야 R의 2방향 밸브, 포트 (A, B), 경로 A→B (h₀ + u).
"""
function domain_two_way_valve(::Type{R}; spool_offset_m=0, keywords...) where {R}
    path = ValvePath(1, 2, valve_parameter(spool_offset_m, :spool_offset_m), 1.0)
    return DomainSpoolValve(R, [path], 2; keywords...)
end

"""
    domain_three_way_valve(R; offset_PA_m=0, offset_AT_m=0, keywords...)

분야 R의 3방향 밸브, 포트 (P, A, T), 경로 P→A (h₀_PA + u), A→T (h₀_AT − u).
"""
function domain_three_way_valve(::Type{R}; offset_PA_m=0, offset_AT_m=0, keywords...) where {R}
    paths = [
        ValvePath(1, 2, valve_parameter(offset_PA_m, :offset_PA_m), 1.0),
        ValvePath(2, 3, valve_parameter(offset_AT_m, :offset_AT_m), -1.0),
    ]
    return DomainSpoolValve(R, paths, 3; keywords...)
end

"""
    domain_four_way_valve(R; offset_PA_m=0, offset_PB_m=0, offset_AT_m=0, offset_BT_m=0, keywords...)

분야 R의 4방향 3위치 밸브, 포트 (P, A, B, T), 경로는 `four_way_paths`.
"""
function domain_four_way_valve(::Type{R}; offset_PA_m=0, offset_PB_m=0, offset_AT_m=0, offset_BT_m=0,
        keywords...) where {R}
    offsets = (valve_parameter(offset_PA_m, :offset_PA_m), valve_parameter(offset_PB_m, :offset_PB_m),
        valve_parameter(offset_AT_m, :offset_AT_m), valve_parameter(offset_BT_m, :offset_BT_m))
    return DomainSpoolValve(R, four_way_paths(offsets), 4; keywords...)
end

"""
    domain_four_way_two_position_valve(R; maximum_opening_m=5e-3, keywords...)

분야 R의 4방향 2위치 밸브. 기본 h₀는 u = 0에서 P→B, A→T가 완전히 열리도록 h_max다 (IL과 같다).
"""
function domain_four_way_two_position_valve(::Type{R}; maximum_opening_m=5e-3, offset_PA_m=0, offset_BT_m=0,
        offset_PB_m=maximum_opening_m, offset_AT_m=maximum_opening_m, keywords...) where {R}
    return domain_four_way_valve(R; maximum_opening_m, offset_PA_m, offset_PB_m, offset_AT_m, offset_BT_m, keywords...)
end

"""
    TwoWayDirectionalValveG(; keywords...)

기체 2방향 밸브 (`domain_two_way_valve(LocalRestrictionG; keywords...)`).
"""
TwoWayDirectionalValveG(; keywords...) = domain_two_way_valve(LocalRestrictionG; keywords...)

"""
    ThreeWayDirectionalValveG(; keywords...)

기체 3방향 밸브 (`domain_three_way_valve`).
"""
ThreeWayDirectionalValveG(; keywords...) = domain_three_way_valve(LocalRestrictionG; keywords...)

"""
    FourWayThreePositionValveG(; keywords...)

기체 4방향 3위치 밸브 (`domain_four_way_valve`).
"""
FourWayThreePositionValveG(; keywords...) = domain_four_way_valve(LocalRestrictionG; keywords...)

"""
    TwoWayDirectionalValveTL(; keywords...)

열 액체 2방향 밸브 (`domain_two_way_valve(LocalRestrictionTL; keywords...)`).
"""
TwoWayDirectionalValveTL(; keywords...) = domain_two_way_valve(LocalRestrictionTL; keywords...)

"""
    ThreeWayDirectionalValveTL(; keywords...)

열 액체 3방향 밸브.
"""
ThreeWayDirectionalValveTL(; keywords...) = domain_three_way_valve(LocalRestrictionTL; keywords...)

"""
    FourWayTwoPositionValveTL(; keywords...)

열 액체 4방향 2위치 밸브.
"""
FourWayTwoPositionValveTL(; keywords...) = domain_four_way_two_position_valve(LocalRestrictionTL; keywords...)

"""
    FourWayThreePositionValveTL(; keywords...)

열 액체 4방향 3위치 밸브.
"""
FourWayThreePositionValveTL(; keywords...) = domain_four_way_valve(LocalRestrictionTL; keywords...)

"""
    TwoWayDirectionalValveMA(; keywords...)

습공기 2방향 밸브.
"""
TwoWayDirectionalValveMA(; keywords...) = domain_two_way_valve(LocalRestrictionMA; keywords...)

"""
    ThreeWayDirectionalValveMA(; keywords...)

습공기 3방향 밸브.
"""
ThreeWayDirectionalValveMA(; keywords...) = domain_three_way_valve(LocalRestrictionMA; keywords...)

"""
    FourWayTwoPositionValveMA(; keywords...)

습공기 4방향 2위치 밸브.
"""
FourWayTwoPositionValveMA(; keywords...) = domain_four_way_two_position_valve(LocalRestrictionMA; keywords...)

"""
    FourWayThreePositionValveMA(; keywords...)

습공기 4방향 3위치 밸브.
"""
FourWayThreePositionValveMA(; keywords...) = domain_four_way_valve(LocalRestrictionMA; keywords...)

"""
    FourWayTwoPositionValve2P(; pressure_recovery=false, keywords...)

2상 유체 4방향 2위치 밸브.
"""
FourWayTwoPositionValve2P(; pressure_recovery=false, keywords...) =
    domain_four_way_two_position_valve(LocalRestriction2P; pressure_recovery, keywords...)

"""
    FourWayThreePositionValve2P(; pressure_recovery=false, keywords...)

2상 유체 4방향 3위치 밸브.
"""
FourWayThreePositionValve2P(; pressure_recovery=false, keywords...) =
    domain_four_way_valve(LocalRestriction2P; pressure_recovery, keywords...)
