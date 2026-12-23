# 작업 502h (lib_fluid_systems): Cylinder Cushion (TL). 구조는 Cylinder Cushion (IL)과 같은 병렬 저항 3개다 (PC 확인, 2026-12-23).
#   1. 쿠션 오리피스: Local Restriction (TL) 꼴, 고정 면적 S_co, 포트 면적 = 피스톤 면적 A_p, 압력 회복 없음.
#   2. 플런저 틈: IL 꼴 ṁ = C_d S √(2ρ̄/(1 − r²)) Δp/(Δp² + Δp_c²)^(1/4), S는 플런저 위치 x로 정한다.
#   3. 체크 밸브 A → B: 같은 IL 꼴, S는 Δp로 정한다.
# ρ̄, ν̄는 두 포트 풍상 온도의 물성 평균이다. 세 저항 모두 에너지를 저장하지 않는다 (Φ_A + Φ_B = 0).

"""
    CushionOrificeTL

쿠션 안 IL 꼴 열액체 오리피스 (플런저 틈 또는 체크 밸브)다. `plunger = true`이면 포트 (A, A#T, B, B#T, C, R)이고
상태 x (dx/dt = v_R − v_C, 시작 x0)로 S = S_leak + (S_pl − S_leak) λ_s, λ = (o x − L_pl)/(D/4)다.
`plunger = false`이면 포트 (A, A#T, B, B#T)이고 S = S_cv,leak + (S_cv,max − S_cv,leak) λ_s,
λ = (p_A − p_B − p_crack)/(p_max − p_crack)다. 매개변수는 `cushion` (`CylinderCushionIL`)에 둔다.

    ṁ = C_d S √(2ρ̄/(1 − r²)) Δp/(Δp² + Δp_c²)^(1/4),  Δp_c = ρ̄/2 (Re_c ν̄/(C_d D_h))²,  D_h = √(4S/π),  r = S/A_p
"""
struct CushionOrificeTL <: Component
    plunger::Bool
    cushion::CylinderCushionIL
    piston_area_m2::Float64
    fluid::ThermalLiquidFluid
end

with_domain_parameters(component::CushionOrificeTL, port_parameters) =
    CushionOrificeTL(component.plunger, component.cushion, component.piston_area_m2, port_parameters[1])

function port_domains(component::CushionOrificeTL)
    if component.plunger
        return (TL_TWO_PORTS..., MechanicalTranslational, MechanicalTranslational)
    end
    return TL_TWO_PORTS
end

function port_node_suffixes(component::CushionOrificeTL)
    if component.plunger
        return (TL_TWO_PORT_SUFFIXES..., "", "")
    end
    return TL_TWO_PORT_SUFFIXES
end

component_internals(::CushionOrificeTL) = 6
component_states(component::CushionOrificeTL) = component.plunger ? 1 : 0
is_linear(::CushionOrificeTL) = false
initial_internals(component::CushionOrificeTL) = two_port_steady_start(component.fluid)

function initial_states(component::CushionOrificeTL)
    if component.plunger
        return [component.cushion.initial_position_m]
    end
    return Float64[]
end

function limit_newton_step!(component::CushionOrificeTL, view, p, step)
    limit_two_port_steady_step!(step, component.fluid, view)
    limit_pressure_sign_flip_step!(step, view, p)
    return nothing
end

"""
    cushion_tl_orifice_flow(area_m2, piston_area_m2, drop_Pa, density, viscosity)

IL 꼴 오리피스 유량 F [kg/s]와 편미분 (∂F/∂Δp, ∂F/∂ρ̄, ∂F/∂ν̄, ∂F/∂S)를 반환한다 (C_d 0.64, Re_c 150).
F = M √ρ̄ Δp q^(−1/4), M = C_d S √(2/(1 − r²)), q = Δp² + Δp_c², Δp_c = k ρ̄ ν̄²/S, k = π (Re_c/C_d)²/8.
"""
function cushion_tl_orifice_flow(area_m2, piston_area_m2, drop_Pa, density, viscosity)
    discharge = CUSHION_DISCHARGE_COEFFICIENT
    area_ratio = area_m2 / piston_area_m2
    flow_factor = discharge * area_m2 * sqrt(2 / (1 - area_ratio^2))
    critical_constant = π * (CUSHION_CRITICAL_REYNOLDS / discharge)^2 / 8
    critical_Pa = critical_constant * density * viscosity^2 / area_m2
    squared_sum = drop_Pa^2 + critical_Pa^2
    root_density = sqrt(density)
    flow = flow_factor * root_density * drop_Pa * squared_sum^(-1 / 4)
    # ∂F/∂Δp = M √ρ̄ q^(−5/4) (q − Δp²/2), ∂F/∂Δp_c = −M √ρ̄ Δp Δp_c q^(−5/4)/2.
    slope_drop = flow_factor * root_density * squared_sum^(-5 / 4) * (squared_sum - drop_Pa^2 / 2)
    slope_critical = -flow_factor * root_density * drop_Pa * critical_Pa * squared_sum^(-5 / 4) / 2
    slope_density = flow / (2 * density) + slope_critical * critical_Pa / density
    slope_viscosity = slope_critical * 2 * critical_Pa / viscosity
    # dM/dS = M/(S (1 − r²)), dΔp_c/dS = −Δp_c/S.
    slope_area = flow / (area_m2 * (1 - area_ratio^2)) - slope_critical * critical_Pa / area_m2
    return flow, slope_drop, slope_density, slope_viscosity, slope_area
end

@inline function evaluate!(residual, jacobian, component::CushionOrificeTL, view, point, mode)
    fluid = component.fluid
    cushion = component.cushion
    density_a, density_b = evaluate_two_port_steady!(residual, jacobian, fluid,
        port_conductance(fluid, component.piston_area_m2), view, point)
    add_energy_balance!(residual, jacobian, view, point, 0.0)

    pressure_a_Pa = across(point, view, 1)
    pressure_b_Pa = across(point, view, 3)
    drop_Pa = pressure_a_Pa - pressure_b_Pa
    # 면적과 dS/dΔp.
    if component.plunger
        diameter = sqrt(4 * cushion.plunger_area_m2 / π)
        fraction = (cushion.orientation * state(point, view, 1) - cushion.plunger_length_m) / (diameter / 4)
        opening, _ = cushion_smoothed_opening(fraction, cushion.smoothing_factor)
        area_m2 = cushion.plunger_leakage_area_m2 + (cushion.plunger_area_m2 - cushion.plunger_leakage_area_m2) * opening
        area_slope = 0.0
    else
        span_Pa = cushion.maximum_pressure_Pa - cushion.cracking_pressure_Pa
        fraction = (drop_Pa - cushion.cracking_pressure_Pa) / span_Pa
        opening, opening_slope = cushion_smoothed_opening(fraction, cushion.smoothing_factor)
        area_span = cushion.check_valve_maximum_area_m2 - cushion.check_valve_leakage_area_m2
        area_m2 = cushion.check_valve_leakage_area_m2 + area_span * opening
        area_slope = area_span * opening_slope / span_Pa
    end

    temperature_a_K = internal(point, view, 5)
    temperature_b_K = internal(point, view, 6)
    viscosity_a = tl_kinematic_viscosity(fluid, temperature_a_K, pressure_a_Pa)
    viscosity_b = tl_kinematic_viscosity(fluid, temperature_b_K, pressure_b_Pa)
    average_density = (density_a.value + density_b.value) / 2
    average_viscosity = (viscosity_a.value + viscosity_b.value) / 2
    flow, slope_drop, slope_density, slope_viscosity, slope_area = cushion_tl_orifice_flow(area_m2,
        component.piston_area_m2, drop_Pa, average_density, average_viscosity)
    # 체크 밸브는 면적이 Δp에 달린다.
    slope_drop += slope_area * area_slope

    # 식 1: ṁ − F(Δp, ρ̄, ν̄) = 0.
    mass_flow_kg_s = internal(point, view, 1)
    row = view.internals[1]
    residual[row] += mass_flow_kg_s - flow
    columns = view.internals
    add_jacobian!(jacobian, row, columns[1], 1.0)
    add_jacobian!(jacobian, row, port_node(view, 1),
        -slope_drop - slope_density * density_a.slope_p / 2 - slope_viscosity * viscosity_a.slope_p / 2)
    add_jacobian!(jacobian, row, port_node(view, 3),
        slope_drop - slope_density * density_b.slope_p / 2 - slope_viscosity * viscosity_b.slope_p / 2)
    add_jacobian!(jacobian, row, columns[5],
        -slope_density * density_a.slope_T / 2 - slope_viscosity * viscosity_a.slope_T / 2)
    add_jacobian!(jacobian, row, columns[6],
        -slope_density * density_b.slope_T / 2 - slope_viscosity * viscosity_b.slope_T / 2)
    return nothing
end

@inline function state_derivatives!(dx, component::CushionOrificeTL, view, point, mode)
    if component.plunger
        # x = x_R − x_C, 포트 5 = C, 6 = R.
        dx[view.states[1]] = across(point, view, 6) - across(point, view, 5)
    end
    return nothing
end

"""
    CylinderCushionTL(; piston_area_m2=0.01, plunger_area_m2=1e-4, plunger_length_m=1e-3, initial_position_m=0,
        orientation=:positive, cushion_orifice_area_m2=1e-6, plunger_leakage_area_m2=1e-7, cracking_pressure_Pa=1e4,
        maximum_pressure_Pa=1e5, check_valve_maximum_area_m2=1e-4, check_valve_leakage_area_m2=1e-10,
        smoothing_factor=0.01)

Simscape Cylinder Cushion (TL)이다. 사용자 마디 (A, B, C, R). `add_component!`가 A–B 사이 병렬 부품 3개로 펼친다:
`name/orifice` (`LocalRestrictionTL` 고정 면적 S_co, 포트 면적 A_p, 회복 없음), `name/plunger`, `name/check_valve`
(`CushionOrificeTL`). A_p (piston_area_m2)는 세 저항의 포트 면적이다. 나머지 매개변수와 식은 `CylinderCushionIL`과 같다.
검사: A_p는 모든 저항 면적보다 크다.
"""
struct CylinderCushionTL
    cushion::CylinderCushionIL
    piston_area_m2::Float64
end

function CylinderCushionTL(; piston_area_m2=0.01, plunger_area_m2=1e-4, plunger_length_m=1e-3, initial_position_m=0,
        orientation=:positive, cushion_orifice_area_m2=1e-6, plunger_leakage_area_m2=1e-7, cracking_pressure_Pa=1e4,
        maximum_pressure_Pa=1e5, check_valve_maximum_area_m2=1e-4, check_valve_leakage_area_m2=1e-10,
        smoothing_factor=0.01)
    cushion = CylinderCushionIL(; plunger_area_m2, plunger_length_m, initial_position_m, orientation,
        cushion_orifice_area_m2, plunger_leakage_area_m2, cracking_pressure_Pa, maximum_pressure_Pa,
        check_valve_maximum_area_m2, check_valve_leakage_area_m2, smoothing_factor)
    piston_area_m2 = positive_liquid_parameter(piston_area_m2, :piston_area_m2)
    largest_area = max(plunger_area_m2, cushion_orifice_area_m2, check_valve_maximum_area_m2)
    if piston_area_m2 <= largest_area
        throw(ArgumentError("piston_area_m2 must be greater than every restriction area"))
    end
    return CylinderCushionTL(cushion, piston_area_m2)
end

"""
    add_component!(network::PhysicalNetwork, name, cushion::CylinderCushionTL, A, B, C, R)

쿠션을 A–B 사이 병렬 부품 3개로 펼친다. 더한 부품 번호의 벡터를 반환한다.
"""
function add_component!(network::PhysicalNetwork, name::AbstractString, cushion::CylinderCushionTL, A::AbstractString,
        B::AbstractString, C::AbstractString, R::AbstractString)
    parameters = cushion.cushion
    orifice = LocalRestrictionTL(; restriction_type=:fixed, restriction_area_m2=parameters.cushion_orifice_area_m2,
        area_m2=cushion.piston_area_m2, discharge_coefficient=CUSHION_DISCHARGE_COEFFICIENT,
        critical_reynolds=CUSHION_CRITICAL_REYNOLDS, pressure_recovery=false)
    plunger = CushionOrificeTL(true, parameters, cushion.piston_area_m2, DEFAULT_THERMAL_LIQUID)
    check_valve = CushionOrificeTL(false, parameters, cushion.piston_area_m2, DEFAULT_THERMAL_LIQUID)
    indices = Int[]
    push!(indices, add_component!(network, "$name/orifice", orifice, A, B))
    push!(indices, add_component!(network, "$name/plunger", plunger, A, B, C, R))
    push!(indices, add_component!(network, "$name/check_valve", check_valve, A, B))
    return indices
end
