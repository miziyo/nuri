# 분야별 오리피스 블록 Orifice (G), Orifice (TL), Orifice (MA), Orifice (2P)와 Flow Coefficient Parameterized Valve (TL).
# 압력-유량 식, 에너지 식, 막힘 흐름은 각 분야의 국부 조임 (Local Restriction) 부품을 그대로 쓴다.
# 이 파일은 조절 부재 위치에서 조임 면적을 정하고, 그 면적의 고정 조임으로 평가를 넘긴다.

"""
    fixed_area_restriction(restriction, area_m2)

국부 조임 부품을 면적 S [m²]가 고정된 같은 타입의 부품으로 바꾼다. 다른 매개변수는 그대로 둔다.
"""
function fixed_area_restriction(restriction::LocalRestrictionG, area_m2)
    return LocalRestrictionG(false, area_m2, restriction.minimum_area_m2, restriction.maximum_area_m2,
        restriction.area_m2, restriction.discharge_coefficient, restriction.laminar_pressure_ratio, restriction.gas,
        restriction.nozzle_flow)
end

"""
    valve_nozzle(restriction)

기체·습공기 국부 조임의 유량 식을 밸브 블록의 이상 노즐 식 (`nozzle_valve_flow`)으로 바꾼다 (작업 175).
Simscape 밸브 (G, MA)는 Local Restriction의 압력 회복 식이 아니라 이 식을 쓴다.
"""
function valve_nozzle(restriction::LocalRestrictionG)
    return LocalRestrictionG(restriction.variable_area, restriction.restriction_area_m2, restriction.minimum_area_m2,
        restriction.maximum_area_m2, restriction.area_m2, restriction.discharge_coefficient,
        restriction.laminar_pressure_ratio, restriction.gas, true)
end

function valve_nozzle(restriction::LocalRestrictionMA)
    return LocalRestrictionMA(restriction.variable_area, restriction.restriction_area_m2, restriction.minimum_area_m2,
        restriction.maximum_area_m2, restriction.area_m2, restriction.discharge_coefficient,
        restriction.laminar_pressure_ratio, restriction.air, true)
end

function fixed_area_restriction(restriction::LocalRestrictionTL, area_m2)
    return LocalRestrictionTL(false, area_m2, restriction.minimum_area_m2, restriction.maximum_area_m2,
        restriction.area_m2, restriction.discharge_coefficient, restriction.critical_reynolds,
        restriction.pressure_recovery, restriction.fluid)
end

function fixed_area_restriction(restriction::LocalRestrictionMA, area_m2)
    return LocalRestrictionMA(false, area_m2, restriction.minimum_area_m2, restriction.maximum_area_m2,
        restriction.area_m2, restriction.discharge_coefficient, restriction.laminar_pressure_ratio, restriction.air,
        restriction.nozzle_flow)
end

function fixed_area_restriction(restriction::LocalRestriction2P, area_m2)
    return LocalRestriction2P(false, area_m2, restriction.minimum_area_m2, restriction.maximum_area_m2,
        restriction.area_m2, restriction.discharge_coefficient, restriction.laminar_pressure_ratio, restriction.fluid,
        restriction.valve_flow, restriction.pressure_recovery)
end

"""
    ValveOpeningArea(; orifice_type=:variable, parameterization=:linear, area_m2=1e-4, closed_position_m=0,
        opening_orientation=:positive, travel_m=5e-3, maximum_area_m2=1e-4, leakage_area_m2=1e-10,
        smoothing_factor=0.01, opening_table_m=[0, 5e-3], area_table_m2=[1e-10, 1e-4])

조절 부재 위치 u [m]에서 오리피스 면적 S [m²]를 정하는 규칙이다.

- `:constant`: S = area_m2 (입력 없음).
- `:variable`, `:linear`: h = o (u − u_closed), λ = h/Δh, S = S_leak + λ_s (S_max − S_leak).
- `:variable`, `:area_table`: S = max(T(h), S_leak) (표 밖은 끝값).

검사: S, Δh, S_max > 0, 0 < S_leak < S_max, 0 ≤ f ≤ 1, 표 격자점 증가, 표 면적 > 0.
"""
struct ValveOpeningArea
    variable_area::Bool
    table_area::Bool
    area_m2::Float64
    closed_position_m::Float64
    orientation::Float64
    travel_m::Float64
    maximum_area_m2::Float64
    leakage_area_m2::Float64
    smoothing_factor::Float64
    opening_table_m::Vector{Float64}
    area_table_m2::Vector{Float64}
end

function ValveOpeningArea(; orifice_type=:variable, parameterization=:linear, area_m2=1e-4, closed_position_m=0,
        opening_orientation=:positive, travel_m=5e-3, maximum_area_m2=1e-4, leakage_area_m2=1e-10,
        smoothing_factor=0.01, opening_table_m=[0, 5e-3], area_table_m2=[1e-10, 1e-4])
    orifice_type = liquid_choice(orifice_type, :orifice_type, (:constant, :variable))
    parameterization = liquid_choice(parameterization, :parameterization, (:linear, :area_table))
    area_m2 = positive_valve_parameter(area_m2, :area_m2)
    closed_position_m = valve_parameter(closed_position_m, :closed_position_m)
    orientation = orientation_sign(opening_orientation)
    travel_m = positive_valve_parameter(travel_m, :travel_m)
    leakage_area_m2, maximum_area_m2 = leakage_and_maximum_area(leakage_area_m2, maximum_area_m2)
    smoothing_factor = smoothing_parameter(smoothing_factor)
    variable_area = orifice_type === :variable
    table_area = variable_area && parameterization === :area_table
    openings_m = Float64[0.0, 1.0]
    areas_m2 = Float64[leakage_area_m2, maximum_area_m2]
    if table_area
        openings_m, areas_m2 = valve_table(opening_table_m, area_table_m2, :area_table_m2)
        for value in areas_m2
            if value <= 0
                throw(ArgumentError("area_table_m2 must be positive"))
            end
        end
    end
    return ValveOpeningArea(variable_area, table_area, area_m2, closed_position_m, orientation, travel_m,
        maximum_area_m2, leakage_area_m2, smoothing_factor, openings_m, areas_m2)
end

"""
    largest_area(rule)

규칙이 낼 수 있는 가장 큰 면적 [m²]이다 (포트 면적 검사에 쓴다).
"""
function largest_area(rule::ValveOpeningArea)
    if !rule.variable_area
        return rule.area_m2
    end
    if rule.table_area
        return maximum(rule.area_table_m2)
    end
    return rule.maximum_area_m2
end

"""
    opening_area(rule, position_m)

조절 부재 위치 u [m]에서 면적 S [m²]를 반환한다.
"""
function opening_area(rule::ValveOpeningArea, position_m)
    if !rule.variable_area
        return rule.area_m2
    end
    opening_m = rule.orientation * (position_m - rule.closed_position_m)
    if rule.table_area
        area_m2, _ = table_value(rule.opening_table_m, rule.area_table_m2, opening_m, :nearest)
        return max(area_m2, rule.leakage_area_m2)
    end
    return linear_opening_area(opening_m, rule.travel_m, rule.maximum_area_m2, rule.leakage_area_m2,
        rule.smoothing_factor)
end

"""
    DomainOrifice(rule, restriction)

분야 R (국부 조임 타입)의 오리피스. `rule` (`ValveOpeningArea`)이 정한 면적으로 국부 조임 `restriction`을 평가한다.
입력은 가변이면 조절 부재 위치 u [m] 하나다.
"""
struct DomainOrifice{R <: Component} <: Component
    rule::ValveOpeningArea
    restriction::R
end

"""
    OrificeG(; port_area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999, opening...)

기체 오리피스. 유량은 `LocalRestrictionG` (막힘 흐름 포함)이고 면적은 `ValveOpeningArea(; opening...)`다.
"""
const OrificeG = DomainOrifice{LocalRestrictionG}

"""
    OrificeTL(; port_area_m2=0.01, discharge_coefficient=0.64, critical_reynolds=150, pressure_recovery=true,
        opening...)

열 액체 오리피스. 유량은 `LocalRestrictionTL`이고 면적은 `ValveOpeningArea(; opening...)`다.
"""
const OrificeTL = DomainOrifice{LocalRestrictionTL}

"""
    OrificeMA(; port_area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999, opening...)

습공기 오리피스. 유량은 `LocalRestrictionMA` (막힘 흐름 포함)이고 면적은 `ValveOpeningArea(; opening...)`다.
"""
const OrificeMA = DomainOrifice{LocalRestrictionMA}

"""
    Orifice2P(; port_area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999,
        pressure_recovery=false, opening...)

2상 유체 오리피스. 유량은 `two_phase_valve_flow`이고 면적은 `ValveOpeningArea(; opening...)`다.
"""
const Orifice2P = DomainOrifice{LocalRestriction2P}

"""
    checked_port_area(rule, port_area_m2)

포트 면적이 규칙의 가장 큰 면적보다 큰지 검사하고 Float64로 반환한다.
"""
function checked_port_area(rule::ValveOpeningArea, port_area_m2)
    port_area_m2 = positive_valve_parameter(port_area_m2, :port_area_m2)
    if largest_area(rule) >= port_area_m2
        throw(ArgumentError("orifice area must be less than port_area_m2"))
    end
    return port_area_m2
end

function DomainOrifice{LocalRestrictionG}(; port_area_m2=0.01, discharge_coefficient=0.64,
        laminar_pressure_ratio=0.999, opening...)
    rule = ValveOpeningArea(; opening...)
    port_area_m2 = checked_port_area(rule, port_area_m2)
    restriction = LocalRestrictionG(; restriction_type=:fixed, restriction_area_m2=largest_area(rule),
        area_m2=port_area_m2, discharge_coefficient, laminar_pressure_ratio)
    return DomainOrifice(rule, valve_nozzle(restriction))
end

function DomainOrifice{LocalRestrictionTL}(; port_area_m2=0.01, discharge_coefficient=0.64, critical_reynolds=150,
        pressure_recovery=true, opening...)
    rule = ValveOpeningArea(; opening...)
    port_area_m2 = checked_port_area(rule, port_area_m2)
    restriction = LocalRestrictionTL(; restriction_type=:fixed, restriction_area_m2=largest_area(rule),
        area_m2=port_area_m2, discharge_coefficient, critical_reynolds, pressure_recovery)
    return DomainOrifice(rule, restriction)
end

function DomainOrifice{LocalRestrictionMA}(; port_area_m2=0.01, discharge_coefficient=0.64,
        laminar_pressure_ratio=0.999, opening...)
    rule = ValveOpeningArea(; opening...)
    port_area_m2 = checked_port_area(rule, port_area_m2)
    restriction = LocalRestrictionMA(; restriction_type=:fixed, restriction_area_m2=largest_area(rule),
        area_m2=port_area_m2, discharge_coefficient, laminar_pressure_ratio)
    return DomainOrifice(rule, valve_nozzle(restriction))
end

function DomainOrifice{LocalRestriction2P}(; port_area_m2=0.01, discharge_coefficient=0.64,
        laminar_pressure_ratio=0.999, pressure_recovery=false, opening...)
    rule = ValveOpeningArea(; opening...)
    port_area_m2 = checked_port_area(rule, port_area_m2)
    restriction = LocalRestriction2P(; restriction_type=:fixed, restriction_area_m2=largest_area(rule),
        area_m2=port_area_m2, discharge_coefficient, laminar_pressure_ratio)
    return DomainOrifice(rule, two_phase_valve(restriction, pressure_recovery))
end

function with_domain_parameters(component::DomainOrifice, port_parameters)
    return DomainOrifice(component.rule, with_domain_parameters(component.restriction, port_parameters))
end

port_domains(component::DomainOrifice) = port_domains(component.restriction)
port_node_suffixes(component::DomainOrifice) = port_node_suffixes(component.restriction)
component_internals(component::DomainOrifice) = component_internals(component.restriction)
initial_internals(component::DomainOrifice) = initial_internals(component.restriction)
component_inputs(component::DomainOrifice) = component.rule.variable_area ? 1 : 0
is_linear(::DomainOrifice) = false

function limit_newton_step!(component::DomainOrifice, view, p, step)
    return limit_newton_step!(component.restriction, view, p, step)
end

@inline function newton_step_scale(component::DomainOrifice, view, p, step)
    return newton_step_scale(component.restriction, view, p, step)
end

"""
    domain_orifice_area(component, view, point)

오리피스의 지금 면적 S [m²]다. 가변이면 입력 1 (조절 부재 위치)을 쓴다.
"""
function domain_orifice_area(component::DomainOrifice, view, point)
    position_m = component.rule.variable_area ? input(point, view, 1) : 0.0
    return opening_area(component.rule, position_m)
end

@inline function evaluate!(residual, jacobian, component::DomainOrifice, view, point, mode)
    area_m2 = domain_orifice_area(component, view, point)
    restriction = fixed_area_restriction(component.restriction, area_m2)
    return evaluate!(residual, jacobian, restriction, view, point, mode)
end

"""
    FlowCoefficientValveTL(; flow_coefficient=:kv, maximum_coefficient=10, leakage_coefficient=1e-6,
        characteristic=:linear, rangeability=50, opening_table=[0, 1], coefficient_table=[1e-6, 10],
        port_area_m2=0.01, discharge_coefficient=0.64, critical_reynolds=150, smoothing_factor=0.01)

유량 계수로 정한 열 액체 밸브. 입력 u는 열림 비 (0…1)다. 유량 계수 K_v [m³/h] (`:cv`이면 C_v [gal/min],
K_v = 0.865 C_v)는 열림 특성으로 정한다.

- `:linear`: K = K_leak + λ_s (K_max − K_leak).
- `:equal_percentage`: K = max(K_max R^(λ_s − 1), K_leak) (R은 rangeability).
- `:quick_opening`: K = K_leak + √λ_s (K_max − K_leak).
- `:table`: K = max(T(λ), K_leak).

정의 q [m³/h] = K_v √(Δp [bar]/(ρ/1000))와 오리피스 식 ṁ = C_d S √(2ρΔp)가 같도록 등가 면적
S = K_v/(36000 √2 C_d)로 바꿔 `LocalRestrictionTL` (압력 회복 없음)로 평가한다.
검사: 0 < K_leak < K_max, R > 1, 등가 최대 면적 < 포트 면적.
"""
struct FlowCoefficientValveTL <: Component
    characteristic::Symbol
    maximum_coefficient::Float64
    leakage_coefficient::Float64
    rangeability::Float64
    smoothing_factor::Float64
    opening_table::Vector{Float64}
    coefficient_table::Vector{Float64}
    restriction::LocalRestrictionTL
end

# K_v [m³/h]를 등가 면적 [m²]로 바꾸는 계수 1/(36000 √2 C_d).
flow_coefficient_area(kv_m3_h, discharge_coefficient) = kv_m3_h / (36000 * sqrt(2) * discharge_coefficient)

function FlowCoefficientValveTL(; flow_coefficient=:kv, maximum_coefficient=10, leakage_coefficient=1e-6,
        characteristic=:linear, rangeability=50, opening_table=[0, 1], coefficient_table=[1e-6, 10],
        port_area_m2=0.01, discharge_coefficient=0.64, critical_reynolds=150, smoothing_factor=0.01)
    flow_coefficient = liquid_choice(flow_coefficient, :flow_coefficient, (:kv, :cv))
    characteristic = liquid_choice(characteristic, :characteristic,
        (:linear, :equal_percentage, :quick_opening, :table))
    leakage_coefficient, maximum_coefficient = leakage_and_maximum_area(leakage_coefficient, maximum_coefficient)
    rangeability = valve_parameter(rangeability, :rangeability)
    if rangeability <= 1
        throw(ArgumentError("rangeability must exceed 1"))
    end
    smoothing_factor = smoothing_parameter(smoothing_factor)
    openings, coefficients = valve_table(opening_table, coefficient_table, :coefficient_table)
    # C_v [gal/min, psi]는 K_v = 0.865 C_v로 바꾼다.
    unit_factor = flow_coefficient === :cv ? 0.865 : 1.0
    maximum_coefficient *= unit_factor
    leakage_coefficient *= unit_factor
    coefficients = coefficients .* unit_factor
    largest = characteristic === :table ? maximum(coefficients) : maximum_coefficient
    discharge_coefficient = positive_valve_parameter(discharge_coefficient, :discharge_coefficient)
    port_area_m2 = positive_valve_parameter(port_area_m2, :port_area_m2)
    largest_area_m2 = flow_coefficient_area(largest, discharge_coefficient)
    if largest_area_m2 >= port_area_m2
        throw(ArgumentError("equivalent valve area must be less than port_area_m2"))
    end
    restriction = LocalRestrictionTL(; restriction_type=:fixed, restriction_area_m2=largest_area_m2,
        area_m2=port_area_m2, discharge_coefficient, critical_reynolds, pressure_recovery=false)
    return FlowCoefficientValveTL(characteristic, maximum_coefficient, leakage_coefficient, rangeability,
        smoothing_factor, openings, coefficients, restriction)
end

function with_domain_parameters(component::FlowCoefficientValveTL, port_parameters)
    restriction = with_domain_parameters(component.restriction, port_parameters)
    return FlowCoefficientValveTL(component.characteristic, component.maximum_coefficient,
        component.leakage_coefficient, component.rangeability, component.smoothing_factor, component.opening_table,
        component.coefficient_table, restriction)
end

port_domains(component::FlowCoefficientValveTL) = port_domains(component.restriction)
port_node_suffixes(component::FlowCoefficientValveTL) = port_node_suffixes(component.restriction)
component_internals(component::FlowCoefficientValveTL) = component_internals(component.restriction)
initial_internals(component::FlowCoefficientValveTL) = initial_internals(component.restriction)
component_inputs(::FlowCoefficientValveTL) = 1
is_linear(::FlowCoefficientValveTL) = false

function limit_newton_step!(component::FlowCoefficientValveTL, view, p, step)
    return limit_newton_step!(component.restriction, view, p, step)
end

"""
    valve_flow_coefficient(component, opening_fraction)

열림 비 λ에서 유량 계수 K_v [m³/h]를 반환한다.
"""
function valve_flow_coefficient(component::FlowCoefficientValveTL, opening_fraction)
    if component.characteristic === :table
        coefficient, _ = table_value(component.opening_table, component.coefficient_table, opening_fraction, :nearest)
        return max(coefficient, component.leakage_coefficient)
    end
    smoothed = smoothed_opening_fraction(opening_fraction, component.smoothing_factor)
    span = component.maximum_coefficient - component.leakage_coefficient
    if component.characteristic === :equal_percentage
        coefficient = component.maximum_coefficient * component.rangeability^(smoothed - 1)
        return max(coefficient, component.leakage_coefficient)
    end
    if component.characteristic === :quick_opening
        return component.leakage_coefficient + sqrt(smoothed) * span
    end
    return component.leakage_coefficient + smoothed * span
end

@inline function evaluate!(residual, jacobian, component::FlowCoefficientValveTL, view, point, mode)
    coefficient = valve_flow_coefficient(component, input(point, view, 1))
    area_m2 = flow_coefficient_area(coefficient, component.restriction.discharge_coefficient)
    restriction = fixed_area_restriction(component.restriction, area_m2)
    return evaluate!(residual, jacobian, restriction, view, point, mode)
end
