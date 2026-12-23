# Simscape Fluids (Hydraulics, SH) Pipe Bend: 곧은 관 마찰과 굽힘 저항 (공통 저항 식, `:reynolds`)의 직렬이다.
# 식은 PC의 Simscape 탐침에서 찾았다 (docs/reports/505h-sh-local-resistances-probe.md).

"""
    HydraulicPipeBend(; diameter_m=0.01, bend_radius_m=0.04, angle_deg=90, roughness_m=15e-6, critical_reynolds=350,
        compressibility=false, initial_pressure_Pa=0)

SH Pipe Bend다. A = π D²/4, 관 길이 L = R θ (θ 라디안).
- 굽힘 저항: K = f_T(D) k_b(R/D) g(θ), K_d = K_r = K, 공통 저항 식 (`sh_resistance_flow`)의 `:reynolds` 방식 (Re_cr).
  k_b는 R/D = 1 … 20의 Crane 표 (선형), g(θ) = 0.0148 θ − 3.9716e-5 θ² (θ [deg]).
- 곧은 관: Δp = f L/D ρ/(2A²) q|q|, Re = |q| D/(A ν), x = clamp((Re − 2000)/2000, 0, 1), s = 3x² − 2x³,
  f = (1 − s) 64/Re + s f_H(Re), f_H = [−1.8 log₁₀(6.9/Re + (ε/(3.7 D))^1.11)]⁻².
- 압축성 없음: A, 관, 저항, B 순서. 내부 미지수 [q, p_m] (p_m은 관과 저항 사이 압력).
- 압축성 있음: A, 저항 (K/2), 관 (L/2), 부피 V = A L, 관 (L/2), 저항 (K/2), B 순서. 상태 p_V (시작 p₀),
  V/E(p_V) dp_V/dt = q_A − q_B, E(p) = E_l (1 + α (p_a/(p_a + p))^(1/n)) / (1 + α p_a^(1/n) E_l/(n (p_a + p)^((n+1)/n))),
  n = 1.4, p_a = p_atm. 내부 미지수 [q_A, p_1, q_B, p_2].
검사: D > 0, 1 ≤ R/D ≤ 20, 0 < θ ≤ 180, ε ≥ 0, Re_cr > 0.
"""
struct HydraulicPipeBend <: Component
    area_m2::Float64
    diameter_m::Float64
    length_m::Float64
    roughness_term::Float64
    bend::SHResistanceLaw
    half_bend::SHResistanceLaw
    compressibility::Bool
    initial_pressure_Pa::Float64
    fluid::HydraulicFluid
end

function HydraulicPipeBend(; diameter_m=0.01, bend_radius_m=0.04, angle_deg=90, roughness_m=15e-6,
        critical_reynolds=350, compressibility=false, initial_pressure_Pa=0)
    diameter_m = positive_liquid_parameter(diameter_m, :diameter_m)
    bend_radius_m = positive_liquid_parameter(bend_radius_m, :bend_radius_m)
    radius_ratio = bend_radius_m / diameter_m
    if radius_ratio < 1 || radius_ratio > 20
        throw(ArgumentError("bend_radius_m/diameter_m must be between 1 and 20"))
    end
    angle_deg = positive_liquid_parameter(angle_deg, :angle_deg)
    if angle_deg > 180
        throw(ArgumentError("angle_deg must not exceed 180"))
    end
    roughness_m = liquid_parameter(roughness_m, :roughness_m)
    if roughness_m < 0
        throw(ArgumentError("roughness_m must be nonnegative"))
    end
    critical_reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)
    compressibility = liquid_flag(compressibility, :compressibility)
    initial_pressure_Pa = liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    area_m2 = π * diameter_m^2 / 4
    friction_factor = fitting_table_lookup(SH_FRICTION_DIAMETERS_MM, SH_FRICTION_FACTORS, 1000 * diameter_m)
    loss = friction_factor * fitting_table_lookup(SH_BEND_RADIUS_RATIOS, SH_BEND_LOSS_RATIOS, radius_ratio) *
        keller_angle_correction(angle_deg)
    bend = SHResistanceLaw(area_m2, diameter_m, loss, loss, :reynolds, 0.999, critical_reynolds)
    half_bend = SHResistanceLaw(area_m2, diameter_m, loss / 2, loss / 2, :reynolds, 0.999, critical_reynolds)
    roughness_term = (roughness_m / (3.7 * diameter_m))^1.11
    return HydraulicPipeBend(area_m2, diameter_m, bend_radius_m * deg2rad(angle_deg), roughness_term, bend, half_bend,
        compressibility, initial_pressure_Pa, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(component::HydraulicPipeBend, port_parameters)
    return HydraulicPipeBend(component.area_m2, component.diameter_m, component.length_m, component.roughness_term,
        component.bend, component.half_bend, component.compressibility, component.initial_pressure_Pa,
        port_parameters[1])
end

port_domains(::HydraulicPipeBend) = (Hydraulic, Hydraulic)
component_internals(component::HydraulicPipeBend) = component.compressibility ? 4 : 2
component_states(component::HydraulicPipeBend) = component.compressibility ? 1 : 0
is_linear(::HydraulicPipeBend) = false
has_state_dependent_coefficients(component::HydraulicPipeBend) = component.compressibility

function initial_states(component::HydraulicPipeBend)
    if component.compressibility
        return [component.initial_pressure_Pa]
    end
    return Float64[]
end

"""
    sh_pipe_bend_friction(component, flow, length_m)

길이 L [m]인 곧은 관을 A에서 B로 흐르는 q [m³/s]의 마찰 압력 차 [Pa]다 (식은 `HydraulicPipeBend`). 이중수를 받는다.
층류 부분은 64/Re를 곱해 64 ν L ρ q/(2 D² A)로 쓴다.
"""
function sh_pipe_bend_friction(component::HydraulicPipeBend, flow, length_m)
    fluid = component.fluid
    density = fluid.density_kg_m3
    viscosity = fluid.kinematic_viscosity_m2_s
    diameter = component.diameter_m
    area = component.area_m2
    laminar_drop = 64 * viscosity * length_m * density * flow / (2 * diameter^2 * area)
    reynolds = abs(flow) * diameter / (area * viscosity)
    if dual_value(reynolds) <= 2000
        return laminar_drop
    end
    fraction = (reynolds - 2000) / 2000
    if dual_value(reynolds) >= 4000
        fraction = one(fraction)
    end
    weight = 3 * fraction^2 - 2 * fraction^3
    # log₁₀ y = ln y/ln 10.
    haaland = (-1.8 * log(6.9 / reynolds + component.roughness_term) / log(10.0))^-2
    turbulent_drop = haaland * length_m / diameter * density / (2 * area^2) * flow * abs(flow)
    return (1 - weight) * laminar_drop + weight * turbulent_drop
end

"""
    sh_bulk_modulus(fluid, pressure_Pa)

섞인 공기가 있는 유효 체적 탄성 계수 E(p) [Pa]다 (계기 압력 p, 식은 `HydraulicPipeBend`).
"""
function sh_bulk_modulus(fluid, pressure_Pa)
    exponent = 1.4
    atmosphere = HYDRAULIC_ATMOSPHERIC_PRESSURE_PA
    liquid = fluid.bulk_modulus_Pa
    air = fluid.air_fraction
    absolute = atmosphere + pressure_Pa
    numerator = 1 + air * (atmosphere / absolute)^(1 / exponent)
    denominator = 1 + air * atmosphere^(1 / exponent) * liquid / (exponent * absolute^((exponent + 1) / exponent))
    return liquid * numerator / denominator
end

# 공통 저항 q(p_from, p_to)를 내부 미지수 행 row (q − R = 0)에 더한다. q는 내부 미지수 flow_index.
@inline function stamp_sh_bend_resistance!(residual, jacobian, law, fluid, view, point, row_index, flow_index,
        pressure_from, column_from, pressure_to, column_to)
    pressures = seed_duals((pressure_from, pressure_to))
    flow = sh_resistance_flow(law, fluid, pressures[1], pressures[2])
    row = view.internals[row_index]
    residual[row] += internal(point, view, flow_index) - flow.value
    add_jacobian!(jacobian, row, view.internals[flow_index], 1.0)
    add_jacobian!(jacobian, row, column_from, -flow.partials[1])
    add_jacobian!(jacobian, row, column_to, -flow.partials[2])
    return nothing
end

# 곧은 관 p_from − p_to − Δp(q) = 0을 행 row에 더한다.
@inline function stamp_sh_bend_pipe!(residual, jacobian, component, view, point, row_index, flow_index,
        pressure_from, column_from, pressure_to, column_to, length_m)
    flow = seed_duals((internal(point, view, flow_index),))[1]
    drop = sh_pipe_bend_friction(component, flow, length_m)
    row = view.internals[row_index]
    residual[row] += pressure_from - pressure_to - drop.value
    add_jacobian!(jacobian, row, column_from, 1.0)
    add_jacobian!(jacobian, row, column_to, -1.0)
    add_jacobian!(jacobian, row, view.internals[flow_index], -drop.partials[1])
    return nothing
end

@inline function evaluate!(residual, jacobian, component::HydraulicPipeBend, view, point, mode)
    fluid = component.fluid
    pressure_a = across(point, view, 1)
    pressure_b = across(point, view, 2)
    node_a = port_node(view, 1)
    node_b = port_node(view, 2)
    if !component.compressibility
        # 내부 미지수 [q, p_m]: 관 (A → m)과 저항 (m → B).
        flow = internal(point, view, 1)
        middle = internal(point, view, 2)
        evaluate_through_source!(residual, view, flow)
        stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
        stamp_sh_bend_pipe!(residual, jacobian, component, view, point, 1, 1, pressure_a, node_a, middle,
            view.internals[2], component.length_m)
        stamp_sh_bend_resistance!(residual, jacobian, component.bend, fluid, view, point, 2, 1, middle,
            view.internals[2], pressure_b, node_b)
        return nothing
    end
    # 내부 미지수 [q_A, p_1, q_B, p_2], 상태 p_V.
    flow_a = internal(point, view, 1)
    pressure_1 = internal(point, view, 2)
    flow_b = internal(point, view, 3)
    pressure_2 = internal(point, view, 4)
    chamber = state(point, view, 1)
    half_length = component.length_m / 2
    add_flow!(residual, view, 1, flow_a)
    add_flow!(residual, view, 2, -flow_b)
    add_jacobian!(jacobian, node_a, view.internals[1], 1.0)
    add_jacobian!(jacobian, node_b, view.internals[3], -1.0)
    stamp_sh_bend_resistance!(residual, jacobian, component.half_bend, fluid, view, point, 1, 1, pressure_a, node_a,
        pressure_1, view.internals[2])
    stamp_sh_bend_pipe!(residual, jacobian, component, view, point, 2, 1, pressure_1, view.internals[2], chamber, 0,
        half_length)
    stamp_sh_bend_pipe!(residual, jacobian, component, view, point, 3, 3, chamber, 0, pressure_2,
        view.internals[4], half_length)
    stamp_sh_bend_resistance!(residual, jacobian, component.half_bend, fluid, view, point, 4, 3, pressure_2,
        view.internals[4], pressure_b, node_b)
    return nothing
end

@inline function state_derivatives!(dx, component::HydraulicPipeBend, view, point, mode)
    if !component.compressibility
        return nothing
    end
    chamber = state(point, view, 1)
    volume_m3 = component.area_m2 * component.length_m
    # V/E(p) dp/dt = q_A − q_B.
    dx[view.states[1]] = sh_bulk_modulus(component.fluid, chamber) / volume_m3 *
        (internal(point, view, 1) - internal(point, view, 3))
    return nothing
end
