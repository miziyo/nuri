# 502c 실린더 쿠션. 플런저 간극, 고정 구멍, 체크 밸브를 병렬로 연결한다.
struct CushionGeometry
    area_m2::Float64
    length_m::Float64
    travel_m::Float64
    bypass_m2::Float64
    gap_leak_m2::Float64
    crack_Pa::Float64
    span_Pa::Float64
    check_area_m2::Float64
    check_leak_m2::Float64
    smoothing::Float64
end

function CushionGeometry(; plunger_area_m2=1e-4, plunger_length_m=1e-3, bypass_area_m2=1e-6,
        plunger_leak_m2=1e-7, cracking_pressure_Pa=1e4, opening_pressure_Pa=1e5,
        check_area_m2=1e-4, check_leak_m2=1e-10, smoothing_factor=0.01)
    area = positive_liquid_parameter(plunger_area_m2, :plunger_area_m2)
    plunger_length = positive_liquid_parameter(plunger_length_m, :plunger_length_m)
    bypass = positive_liquid_parameter(bypass_area_m2, :bypass_area_m2)
    leak = positive_liquid_parameter(plunger_leak_m2, :plunger_leak_m2)
    crack = positive_liquid_parameter(cracking_pressure_Pa, :cracking_pressure_Pa)
    full = positive_liquid_parameter(opening_pressure_Pa, :opening_pressure_Pa)
    check = positive_liquid_parameter(check_area_m2, :check_area_m2)
    check_leak = positive_liquid_parameter(check_leak_m2, :check_leak_m2)
    if leak >= area || check_leak >= check
        throw(ArgumentError("leakage areas must be smaller than the respective open areas"))
    end
    if full <= crack
        throw(ArgumentError("opening_pressure_Pa must exceed cracking_pressure_Pa"))
    end
    # 플런저 지름의 1/4만큼 이동하면 간극이 완전히 열린다.
    travel = sqrt(area / π) / 2
    return CushionGeometry(area, plunger_length, travel, bypass, leak, crack, full - crack,
        check, check_leak, smoothing_parameter(smoothing_factor))
end

struct CylinderCushion{M,T} <: Component
    geometry::CushionGeometry
    direction::Float64
    start_m::Float64
    medium::T
end

"""
    CylinderCushionIL(; plunger_area_m2=1e-4, plunger_length_m=1e-3, initial_position_m=0, ...)

등온 액체 포트 A, B와 병진 포트 R, C가 있는 실린더 쿠션이다.
dx/dt = v_R − v_C이고 간극은 ε x = L부터 L + D/4까지 열린다.
ṁ_A = ṁ_간극 + ṁ_고정 + ṁ_체크 = −ṁ_B다. 체크 밸브는 A에서 B 방향으로 열린다.
"""
const CylinderCushionIL = CylinderCushion{MechanicalTranslational,IsothermalLiquidFluid}

"""
    CylinderCushionILPB(; plunger_area_m2=1e-4, plunger_length_m=1e-3, ...)

위치 기반 실린더 쿠션. 포트 (Af, Bf, B, F), 간극 위치 x = x_F − x_B [m]다.
시작 변위는 두 병진 절점에서 얻는다. 질량 유량은 세 병렬 경로의 합이다.
"""
const CylinderCushionILPB = CylinderCushion{MechanicalTranslationalPB,IsothermalLiquidFluid}

"""
    CylinderCushionTL(; piston_area_m2=0.01, plunger_area_m2=1e-4, initial_position_m=0, ...)

열액체 포트 A, B와 병진 포트 R, C가 있는 실린더 쿠션이다. dx/dt = v_R − v_C다.
세 병렬 조임은 각각 질량과 에너지를 보존한다. Σṁ = 0, ΣΦ = 0이다.
"""
const CylinderCushionTL = CylinderCushion{MechanicalTranslational,LocalRestrictionTL}

function cushion_direction(orientation)
    selection = liquid_choice(orientation, :orientation, (:positive, :negative))
    return selection === :positive ? 1.0 : -1.0
end

function CylinderCushionIL(; orientation=:positive, initial_position_m=0, geometry...)
    start = liquid_parameter(initial_position_m, :initial_position_m)
    return CylinderCushionIL(CushionGeometry(; geometry...), cushion_direction(orientation), start,
        DEFAULT_ISOTHERMAL_LIQUID)
end

function CylinderCushionILPB(; geometry...)
    return CylinderCushionILPB(CushionGeometry(; geometry...), 1.0, 0.0, DEFAULT_ISOTHERMAL_LIQUID)
end

function CylinderCushionTL(; piston_area_m2=0.01, orientation=:positive, initial_position_m=0, geometry...)
    start = liquid_parameter(initial_position_m, :initial_position_m)
    dimensions = CushionGeometry(; geometry...)
    largest = max(dimensions.area_m2, dimensions.check_area_m2, dimensions.bypass_m2)
    restriction = LocalRestrictionTL(; restriction_type=:fixed, restriction_area_m2=largest,
        area_m2=piston_area_m2, pressure_recovery=false)
    return CylinderCushionTL(dimensions, cushion_direction(orientation), start, restriction)
end

port_domains(::CylinderCushion{M,IsothermalLiquidFluid}) where {M} = (IsothermalLiquid, IsothermalLiquid, M, M)
port_domains(::CylinderCushionTL) = (TL_TWO_PORTS..., MechanicalTranslational, MechanicalTranslational)
port_node_suffixes(::CylinderCushionTL) = (TL_TWO_PORT_SUFFIXES..., "", "")
component_states(::CylinderCushion) = 1
initial_states(component::CylinderCushion) = [component.start_m]
initial_states(::CylinderCushionILPB, displacements) = [displacements[4] - displacements[3]]
is_linear(::CylinderCushion) = false

function with_domain_parameters(component::CylinderCushion{M,IsothermalLiquidFluid}, parameters) where {M}
    return typeof(component)(component.geometry, component.direction, component.start_m, parameters[1])
end

function with_domain_parameters(component::CylinderCushionTL, parameters)
    return CylinderCushionTL(component.geometry, component.direction, component.start_m,
        with_domain_parameters(component.medium, parameters))
end

@inline function state_derivatives!(dx, component::CylinderCushion, view, point, mode)
    rod = component isa CylinderCushionTL ? 5 : 3
    velocity = across(point, view, rod) - across(point, view, rod + 1)
    dx[view.states[1]] = component isa CylinderCushionILPB ? -velocity : velocity
    return nothing
end

# 양 끝에서 포화하는 개도와 기울기다. R2026a의 쿠션은 양 끝을 이차식으로 잇는다.
@inline function cushion_fraction(fraction, smoothing)
    if fraction <= 0
        return 0.0, 0.0
    elseif fraction >= 1
        return 1.0, 0.0
    end
    normalization = 1 - smoothing / 2
    if fraction < smoothing / 2
        return fraction^2 / (smoothing * normalization), 2 * fraction / (smoothing * normalization)
    elseif fraction > normalization
        remainder = 1 - fraction
        return 1 - remainder^2 / (smoothing * normalization), 2 * remainder / (smoothing * normalization)
    end
    return (fraction - smoothing / 4) / normalization, 1 / normalization
end

@inline function cushion_areas(component, position, difference)
    geometry = component.geometry
    lift = component.direction * position - geometry.length_m
    opening, _ = cushion_fraction(lift / geometry.travel_m, geometry.smoothing)
    gap = geometry.gap_leak_m2 + opening * (geometry.area_m2 - geometry.gap_leak_m2)
    ratio = (difference - geometry.crack_Pa) / geometry.span_Pa
    check_opening, slope = cushion_fraction(ratio, geometry.smoothing)
    span = geometry.check_area_m2 - geometry.check_leak_m2
    check = geometry.check_leak_m2 + check_opening * span
    return gap, geometry.bypass_m2, check, slope * span / geometry.span_Pa
end

# Δp_c ∝ 1/S이므로 면적에 따른 유량 미분은 ṁ/S · (1 + Δp_c²/(2(Δp² + Δp_c²)))다.
@inline function cushion_il_flow(fluid, area, pressure_a, pressure_b)
    return liquid_orifice_mass_flow(fluid, area, Inf, 0.64, 150, false, pressure_a, pressure_b)
end

@inline function evaluate!(residual, jacobian, component::CylinderCushion{M,IsothermalLiquidFluid},
        view, point, mode) where {M}
    fluid = component.medium
    pressure_a = across(point, view, 1)
    pressure_b = across(point, view, 2)
    difference = pressure_a - pressure_b
    gap, bypass, check, slope = cushion_areas(component, state(point, view, 1), difference)
    gap_flow = cushion_il_flow(fluid, gap, pressure_a, pressure_b)
    bypass_flow = cushion_il_flow(fluid, bypass, pressure_a, pressure_b)
    check_flow = cushion_il_flow(fluid, check, pressure_a, pressure_b)
    total = gap_flow[1] + bypass_flow[1] + check_flow[1]
    slope_a = gap_flow[2] + bypass_flow[2] + check_flow[2]
    slope_b = gap_flow[3] + bypass_flow[3] + check_flow[3]
    if slope != 0 && !(jacobian isa NoJacobian)
        density = (liquid_density(fluid, pressure_a) + liquid_density(fluid, pressure_b)) / 2
        critical = density * π / (8 * check) * (150 * fluid.kinematic_viscosity_m2_s / 0.64)^2
        ratio = critical^2 / (difference^2 + critical^2)
        correction = check_flow[1] / check * (1 + ratio / 2) * slope
        slope_a += correction
        slope_b -= correction
    end
    return evaluate_liquid_flow!(residual, jacobian, view, total, slope_a, slope_b)
end

# 열액체의 세 경로는 질량 유량, 양쪽 에너지 유량, 내부 에너지, 양쪽 풍상 온도를 따로 갖는다.
component_internals(::CylinderCushionTL) = 18
initial_internals(component::CylinderCushionTL) = repeat(initial_internals(component.medium), 3)

@inline function cushion_branch(view, index)
    start = first(view.internals) + 6 * (index - 1)
    return LocalView(view.nodes, start:(start + 5), 1:0, 1:0, 1:0, 1:0)
end

function limit_newton_step!(component::CylinderCushionTL, view, point, step)
    for i in 1:3
        limit_newton_step!(component.medium, cushion_branch(view, i), point, step)
    end
    return nothing
end

# 제곱근 유량식에서 뉴턴 보정이 차압 부호를 뒤집으면 반대쪽 압력으로 진동하기 쉽다.
# 압력차가 0에 가까워지는 지점까지 보정을 줄인다. 잔차와 최종 해는 바꾸지 않는다.
@inline function newton_step_scale(::CylinderCushionTL, view, point, step)
    first_pressure = across(point, view, 1)
    second_pressure = across(point, view, 3)
    difference = first_pressure - second_pressure
    if abs(difference) <= 1e-9 * max(abs(first_pressure), abs(second_pressure), 1.0)
        return 1.0
    end
    first_node = port_node(view, 1)
    second_node = port_node(view, 3)
    change = (first_node == 0 ? 0.0 : step[first_node]) - (second_node == 0 ? 0.0 : step[second_node])
    if change / difference > 1
        return clamp(difference / change, 0.25, 0.75)
    end
    return 1.0
end

# 가변 간극과 체크 밸브는 압력차를 임계 압력으로 평활화한다. 고정 구멍은 LocalRestrictionTL을 쓴다.
# ṁ = C_d S √(2ρ̄/(1−r²)) Δp / (Δp²+Δp_c²)^(1/4), Δp_c = π(Re_c μ̄/C_d)²/(8ρ̄ S).
# μ̄는 두 포트의 동적 점도 평균이다. 물성표 보간 뒤 μ̄/ρ̄와 동점성 계수의 평균은 다르다.
function evaluate_cushion_branch!(residual, jacobian, restriction, area, area_slope, view, point)
    fluid = restriction.fluid
    conductance = port_conductance(fluid, restriction.area_m2)
    density_a, density_b = evaluate_two_port_steady!(residual, jacobian, fluid, conductance, view, point)
    add_energy_balance!(residual, jacobian, view, point, 0.0)
    pressure_a = across(point, view, 1)
    pressure_b = across(point, view, 3)
    difference = pressure_a - pressure_b
    viscosity_a = tl_dynamic_viscosity(fluid, internal(point, view, 5), pressure_a)
    viscosity_b = tl_dynamic_viscosity(fluid, internal(point, view, 6), pressure_b)
    density = (density_a.value + density_b.value) / 2
    viscosity = (viscosity_a.value + viscosity_b.value) / 2
    ratio = area / restriction.area_m2
    discharge = restriction.discharge_coefficient
    critical = π / (8 * density * area) * (restriction.critical_reynolds * viscosity / discharge)^2
    squared = difference^2 + critical^2
    factor = discharge * area * sqrt(2 * density / (1 - ratio^2)) * squared^(-1 / 4)
    flow = factor * difference
    columns = view.internals
    row = columns[1]
    residual[row] += internal(point, view, 1) - flow
    if jacobian isa NoJacobian
        return nothing
    end
    weight = critical^2 / squared
    # 조임의 단면적, 압력차, 두 포트 물성에 대한 유량 편미분이다.
    area_derivative = flow / area * (1 / (1 - ratio^2) + weight / 2)
    drop_derivative = factor * (1 + weight) / 2 + area_derivative * area_slope
    density_derivative = flow * (1 + weight) / (2 * density)
    viscosity_derivative = -flow * weight / viscosity
    add_jacobian!(jacobian, row, row, 1.0)
    add_jacobian!(jacobian, row, port_node(view, 1), -drop_derivative -
        (density_derivative * density_a.slope_p + viscosity_derivative * viscosity_a.slope_p) / 2)
    add_jacobian!(jacobian, row, port_node(view, 3), drop_derivative -
        (density_derivative * density_b.slope_p + viscosity_derivative * viscosity_b.slope_p) / 2)
    add_jacobian!(jacobian, row, columns[5],
        -(density_derivative * density_a.slope_T + viscosity_derivative * viscosity_a.slope_T) / 2)
    add_jacobian!(jacobian, row, columns[6],
        -(density_derivative * density_b.slope_T + viscosity_derivative * viscosity_b.slope_T) / 2)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::CylinderCushionTL, view, point, mode)
    difference = across(point, view, 1) - across(point, view, 3)
    gap, bypass, check, slope = cushion_areas(component, state(point, view, 1), difference)
    for (i, area) in enumerate((gap, bypass, check))
        branch = cushion_branch(view, i)
        if i == 2
            restriction = fixed_area_restriction(component.medium, area)
            evaluate!(residual, jacobian, restriction, branch, point, mode)
        else
            area_slope = i == 3 ? slope : 0.0
            evaluate_cushion_branch!(residual, jacobian, component.medium, area, area_slope, branch, point)
        end
    end
    return nothing
end

const CUSHION_GEOMETRY_KEYS = (area_plunger=:plunger_area_m2, length_plunger=:plunger_length_m,
    area_cushion_orifice=:bypass_area_m2, area_leak_plunger=:plunger_leak_m2,
    p_crack_differential=:cracking_pressure_Pa, press_max_differential=:opening_pressure_Pa,
    check_valve_area_max=:check_area_m2, check_valve_area_leak=:check_leak_m2, smoothing_factor=:smoothing_factor)
const CUSHION_POSITION_KEYS = merge(CUSHION_GEOMETRY_KEYS, (x0=:initial_position_m, mech_orientation=:orientation))
register_network_component!("cylinder_cushion_il", CylinderCushionIL, CUSHION_POSITION_KEYS;
    symbol_keywords=(:orientation,))
register_network_component!("cylinder_cushion_il_pb", CylinderCushionILPB, CUSHION_GEOMETRY_KEYS)
register_network_component!("cylinder_cushion_tl", CylinderCushionTL,
    merge(CUSHION_POSITION_KEYS, (piston_area=:piston_area_m2,)); symbol_keywords=(:orientation,))
