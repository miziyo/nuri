# 등온 액체 굽은 관 (Simscape Fluids Pipe Bend (IL)): 굽힘 손실, 벽 마찰, 높이 차, 선택적 액체 압축성.

# 층류 마찰 상수 λ와 층류·난류 경계 레이놀즈 수.
const PIPE_BEND_LAMINAR_FRICTION = 64.0
const PIPE_BEND_LAMINAR_REYNOLDS = 2000.0
const PIPE_BEND_TURBULENT_REYNOLDS = 4000.0

"""
    pipe_bend_half_loss(bend, mass_flow, density, viscosity_m2_s=bend.fluid.kinematic_viscosity_m2_s)

굽은 관 절반 (포트에서 가운데 절점까지)의 압력 손실 [Pa]이다. ṁ은 포트에서 관으로 들어가는 방향이 양이다.
L = r θ (θ [rad]), S = π d²/4, Re = |ṁ| d/(S ν ρ).

- 층류 (Re ≤ 2000): Δp = ν λ/(2 d² S) · (L/2) · ṁ, λ = 64.
- 난류 (Re ≥ 4000): Δp = (f_D L/(2d) + K/2) · ṁ |ṁ|/(2 ρ S²),
  f_D = 1/(−1.8 log₁₀(6.9/Re + (ε/(3.7 d))^1.11))² (Haaland).
- 그 사이: w = 3u² − 2u³, u = (Re − 2000)/2000로 (1 − w) Δp_lam + w Δp_tur.

ṁ, ρ, ν는 이중수여도 된다. `bend`는 diameter_m, area_m2, length_m, roughness_term, loss_coefficient를 가진다.
"""
function pipe_bend_half_loss(bend, mass_flow, density, viscosity_m2_s=bend.fluid.kinematic_viscosity_m2_s)
    diameter_m = bend.diameter_m
    area_m2 = bend.area_m2
    length_m = bend.length_m
    laminar = viscosity_m2_s * PIPE_BEND_LAMINAR_FRICTION / (2 * diameter_m^2 * area_m2) * (length_m / 2) * mass_flow
    reynolds = abs(mass_flow) * diameter_m / (area_m2 * viscosity_m2_s * density)
    if reynolds <= PIPE_BEND_LAMINAR_REYNOLDS
        return laminar
    end
    # Haaland 마찰 계수. log₁₀ x = ln x/ln 10.
    argument = 6.9 / reynolds + bend.roughness_term
    friction_factor = 1 / (-1.8 * log(argument) / log(10.0))^2
    loss_factor = friction_factor * length_m / (2 * diameter_m) + bend.loss_coefficient / 2
    turbulent = loss_factor * mass_flow * abs(mass_flow) / (2 * density * area_m2^2)
    if reynolds >= PIPE_BEND_TURBULENT_REYNOLDS
        return turbulent
    end
    # 층류와 난류 사이의 3차 이음.
    u = (reynolds - PIPE_BEND_LAMINAR_REYNOLDS) / (PIPE_BEND_TURBULENT_REYNOLDS - PIPE_BEND_LAMINAR_REYNOLDS)
    weight = 3 * u^2 - 2 * u^3
    return (1 - weight) * laminar + weight * turbulent
end

"""
    PipeBendIL(; diameter_m=0.01, bend_radius_m=0.04, angle_deg=90, elevation_gain_m=0, gravity_m_s2=9.81,
        roughness_m=15e-6, dynamic_compressibility=false, initial_pressure_Pa=101325)

지름 d [m], 굽힘 반지름 r [m], 굽힘 각 θ [deg]인 굽은 관이다. 길이 L = r θ (θ [rad]), S = π d²/4, V = S L.
굽힘 손실 계수 K = C_angle · f_T · (Crane 90° 표 (r/d)), C_angle = 0.0148 θ − 3.9716·10⁻⁵ θ² (θ [deg]),
f_T = Crane 표 (d), 표 밖은 끝값이다. 절반 손실 Δp_X = `pipe_bend_half_loss`이고 Δz는 A에서 B로의 높이 증가다.

- 압축성 없음 (내부 미지수 ṁ = ṁ_A = −ṁ_B): p_A − p_B = 2 Δp(ṁ, ρ̄) + ρ̄ g Δz, ρ̄ = ρ((p_A + p_B)/2).
- 압축성 있음 (상태 p_I, 내부 미지수 ṁ_A, ṁ_B): p_A − p_I = Δp(ṁ_A, ρ_I) + ρ_I g Δz/2,
  p_B − p_I = Δp(ṁ_B, ρ_I) − ρ_I g Δz/2, V (dρ/dp)(p_I) dp_I/dt = ṁ_A + ṁ_B, ρ_I = ρ(p_I).
검사: d, r, ε > 0, 0 < θ ≤ 180, g ≥ 0, Δz 유한, 시작 압력 > 0.
"""
struct PipeBendIL <: Component
    diameter_m::Float64
    area_m2::Float64
    length_m::Float64
    loss_coefficient::Float64
    roughness_term::Float64
    elevation_gain_m::Float64
    gravity_m_s2::Float64
    dynamic_compressibility::Bool
    initial_pressure_Pa::Float64
    fluid::IsothermalLiquidFluid
end

function PipeBendIL(; diameter_m=0.01, bend_radius_m=0.04, angle_deg=90, elevation_gain_m=0, gravity_m_s2=9.81,
        roughness_m=15e-6, dynamic_compressibility=false, initial_pressure_Pa=101325)
    diameter_m = positive_liquid_parameter(diameter_m, :diameter_m)
    bend_radius_m = positive_liquid_parameter(bend_radius_m, :bend_radius_m)
    angle_deg = check_liquid_angle(angle_deg, :angle_deg, 180)
    elevation_gain_m = liquid_parameter(elevation_gain_m, :elevation_gain_m)
    gravity_m_s2 = liquid_parameter(gravity_m_s2, :gravity_m_s2)
    if gravity_m_s2 < 0
        throw(ArgumentError("gravity_m_s2 must be nonnegative"))
    end
    roughness_m = positive_liquid_parameter(roughness_m, :roughness_m)
    dynamic_compressibility = liquid_flag(dynamic_compressibility, :dynamic_compressibility)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)

    # 굽힘 손실 계수 K = C_angle f_T (K_90/f_T)(r/d).
    friction_factor = crane_friction_factor(diameter_m)
    bend_ratio = fitting_table_lookup(CRANE_BEND_RADIUS_RATIOS, CRANE_BEND_LOSS_RATIOS, bend_radius_m / diameter_m)
    loss_coefficient = keller_angle_correction(angle_deg) * friction_factor * bend_ratio
    length_m = bend_radius_m * deg2rad(angle_deg)
    area_m2 = π * diameter_m^2 / 4
    # Haaland 식의 거칠기 항 (ε/(3.7 d))^1.11.
    roughness_term = (roughness_m / (3.7 * diameter_m))^1.11
    return PipeBendIL(diameter_m, area_m2, length_m, loss_coefficient, roughness_term, elevation_gain_m,
        gravity_m_s2, dynamic_compressibility, initial_pressure_Pa, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::PipeBendIL, port_parameters)
    fluid = port_parameters[1]
    if component.dynamic_compressibility && component.initial_pressure_Pa < fluid.minimum_pressure_Pa
        throw(ArgumentError("PipeBendIL initial_pressure_Pa must be at least the minimum valid pressure"))
    end
    return PipeBendIL(component.diameter_m, component.area_m2, component.length_m, component.loss_coefficient,
        component.roughness_term, component.elevation_gain_m, component.gravity_m_s2,
        component.dynamic_compressibility, component.initial_pressure_Pa, fluid)
end

port_domains(::PipeBendIL) = (IsothermalLiquid, IsothermalLiquid)
component_states(component::PipeBendIL) = component.dynamic_compressibility ? 1 : 0
component_internals(component::PipeBendIL) = component.dynamic_compressibility ? 2 : 1

# 압축성이 없으면 ṁ이 암시 꼴 미지수라서 첫 Newton 걸음을 자른다. 층류가 끝나는 Re = 2000의 유량을 ṁ_c로 쓴다.
function limit_newton_step!(component::PipeBendIL, view, p, step)
    if !component.dynamic_compressibility
        limit_liquid_implicit_flow_step!(step, view, p, component.fluid, component.area_m2, component.diameter_m, 2000)
    end
    return nothing
end
is_linear(::PipeBendIL) = false
has_state_dependent_coefficients(component::PipeBendIL) = component.dynamic_compressibility

function initial_states(component::PipeBendIL)
    if component.dynamic_compressibility
        return [component.initial_pressure_Pa]
    end
    return Float64[]
end

@inline function evaluate!(residual, jacobian, component::PipeBendIL, view, point, mode)
    if component.dynamic_compressibility
        return evaluate_compressible_bend!(residual, jacobian, component, view, point)
    end
    fluid = component.fluid
    pressure_a, pressure_b, mass_flow = seed_duals((across(point, view, 1), across(point, view, 2),
        internal(point, view, 1)))
    density = liquid_density_dual(fluid, (pressure_a + pressure_b) / 2)
    # p_A − p_B = Δp_A − Δp_B + ρ g Δz, Δp_B = Δp(−ṁ) = −Δp(ṁ).
    gravity_drop = density * component.gravity_m_s2 * component.elevation_gain_m
    equation = pressure_a - pressure_b - 2 * pipe_bend_half_loss(component, mass_flow, density) - gravity_drop
    return stamp_liquid_internal_flow!(residual, jacobian, view, mass_flow.value, equation)
end

# 압축성 있음: 포트마다 p_X − p_I − Δp(ṁ_X, ρ_I) ∓ ρ_I g Δz/2 = 0. p_I는 상태라서 편미분에 들지 않는다.
@inline function evaluate_compressible_bend!(residual, jacobian, component::PipeBendIL, view, point)
    pressure_inside_Pa = state(point, view, 1)
    density_kg_m3 = liquid_density(component.fluid, pressure_inside_Pa)
    half_gravity_Pa = density_kg_m3 * component.gravity_m_s2 * component.elevation_gain_m / 2
    for port in 1:2
        node = port_node(view, port)
        column = view.internals[port]
        mass_flow_kg_s = internal(point, view, port)
        add_flow!(residual, view, port, mass_flow_kg_s)
        add_jacobian!(jacobian, node, column, 1.0)

        pressure, mass_flow = seed_duals((across(point, view, port), mass_flow_kg_s))
        gravity_term = port == 1 ? half_gravity_Pa : -half_gravity_Pa
        equation = pressure - pressure_inside_Pa - pipe_bend_half_loss(component, mass_flow, density_kg_m3) - gravity_term
        stamp_dual_rows!(residual, jacobian, (column,), (node, column), (equation,))
    end
    return nothing
end

@inline function state_derivatives!(dx, component::PipeBendIL, view, point, mode)
    if !component.dynamic_compressibility
        return nothing
    end
    pressure_inside_Pa = state(point, view, 1)
    volume_m3 = component.area_m2 * component.length_m
    capacity = volume_m3 * liquid_density_derivative(component.fluid, pressure_inside_Pa)
    dx[view.states[1]] = (internal(point, view, 1) + internal(point, view, 2)) / capacity
    return nothing
end
