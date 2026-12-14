# 등온 액체 관: 벽 마찰 (층류·난류 이음), 액체 압축성, 유체 관성.

"""
    pipe_friction_loss(pipe, mass_flow_kg_s, density_kg_m3, effective_length_m)

관 벽 마찰의 압력 손실 Δp [Pa]와 편미분 (∂Δp/∂ṁ, ∂Δp/∂ρ)를 반환한다.
Re = |ṁ| D_h/(S μ), μ = ν ρ. 층류 Δp_lam = ṁ ν f_s L/(2 D_h² S),
난류 Δp_tur = ṁ |ṁ| f L/(2 ρ D_h S²), f = 1/(−1.8 log₁₀(6.9/max(Re, 1) + (ε/(3.7 D_h))^1.11))² (Haaland).
Re_lam < Re < Re_tur에서는 w = 3u² − 2u³, u = (Re − Re_lam)/(Re_tur − Re_lam)로 (1 − w) Δp_lam + w Δp_tur다.
"""
function pipe_friction_loss(pipe, mass_flow_kg_s, density_kg_m3, effective_length_m)
    viscosity_m2_s = pipe.fluid.kinematic_viscosity_m2_s
    diameter_m = pipe.hydraulic_diameter_m
    area_m2 = pipe.area_m2
    flow_size = abs(mass_flow_kg_s)
    flow_sign = mass_flow_kg_s >= 0 ? 1.0 : -1.0

    # 층류 손실은 ρ에 의존하지 않는다 (μ/ρ = ν).
    laminar_factor = viscosity_m2_s * pipe.shape_factor * effective_length_m / (2 * diameter_m^2 * area_m2)
    laminar_Pa = laminar_factor * mass_flow_kg_s
    reynolds = flow_size * diameter_m / (area_m2 * viscosity_m2_s * density_kg_m3)
    if reynolds <= pipe.laminar_reynolds
        return laminar_Pa, laminar_factor, 0.0
    end

    # Haaland 마찰 계수 f(Re)와 df/dRe. Re < 1이면 Re = 1로 둔다.
    clipped_reynolds = max(reynolds, 1.0)
    argument = 6.9 / clipped_reynolds + pipe.roughness_term
    logarithm = log10(argument)
    friction_factor = 1 / (1.8 * logarithm)^2
    friction_slope = 0.0
    if reynolds > 1
        # df/dRe = 2 · 6.9/(1.8² log₁₀(g)³ g ln 10 Re²).
        friction_slope = 2 * 6.9 / (1.8^2 * logarithm^3 * argument * log(10) * clipped_reynolds^2)
    end
    turbulent_factor = effective_length_m / (2 * diameter_m * area_m2^2)
    squared_flow = mass_flow_kg_s * flow_size
    turbulent_Pa = squared_flow * friction_factor * turbulent_factor / density_kg_m3

    # Re의 편미분: ∂Re/∂ṁ = sign(ṁ) Re/|ṁ|, ∂Re/∂ρ = −Re/ρ.
    reynolds_flow_slope = flow_sign * diameter_m / (area_m2 * viscosity_m2_s * density_kg_m3)
    reynolds_density_slope = -reynolds / density_kg_m3
    turbulent_flow_slope = 2 * flow_size * friction_factor * turbulent_factor / density_kg_m3 +
        squared_flow * turbulent_factor / density_kg_m3 * friction_slope * reynolds_flow_slope
    turbulent_density_slope = -turbulent_Pa / density_kg_m3 +
        squared_flow * turbulent_factor / density_kg_m3 * friction_slope * reynolds_density_slope
    if reynolds >= pipe.turbulent_reynolds
        return turbulent_Pa, turbulent_flow_slope, turbulent_density_slope
    end

    # 층류와 난류 사이의 3차 이음.
    span = pipe.turbulent_reynolds - pipe.laminar_reynolds
    u = (reynolds - pipe.laminar_reynolds) / span
    weight = 3 * u^2 - 2 * u^3
    weight_slope = 6 * u * (1 - u) / span
    loss_Pa = (1 - weight) * laminar_Pa + weight * turbulent_Pa
    gap_Pa = turbulent_Pa - laminar_Pa
    flow_slope = (1 - weight) * laminar_factor + weight * turbulent_flow_slope + gap_Pa * weight_slope * reynolds_flow_slope
    density_slope = weight * turbulent_density_slope + gap_Pa * weight_slope * reynolds_density_slope
    return loss_Pa, flow_slope, density_slope
end

"""
    PipeIL(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1128, added_length_m=1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, dynamic_compressibility=true,
        fluid_inertia=false, initial_pressure_Pa=101325, initial_mass_flow_kg_s=0)

길이 L, 단면적 S, 수력 직경 D_h인 관이다. 마찰 길이는 L + L_add이며 손실 Δp(ṁ, ρ, 길이)는 `pipe_friction_loss`다.
ṁ_A, ṁ_B는 포트 A, B에서 관으로 들어가는 질량 유량이다.
- 압축성 없음: ṁ_A + ṁ_B = 0, p_A − p_B = Δp(ṁ_A, ρ((p_A + p_B)/2), L + L_add).
- 압축성 있음 (상태 p_I): V (dρ/dp)(p_I) dp_I/dt = ṁ_A + ṁ_B, V = S L.
  관성이 없으면 p_A − p_I = Δp(ṁ_A, ρ(p_I), (L + L_add)/2), B도 같다.
  관성이 있으면 (상태 ṁ_A, ṁ_B) p_A − p_I = (L/(2S)) dṁ_A/dt + Δp(ṁ_A, ρ(p_I), (L + L_add)/2), B도 같다.
검사: L, S, D_h, ε, Re_lam, f_s > 0, L_add ≥ 0, Re_tur > Re_lam, 시작 압력 > 0. 관성은 압축성이 있을 때만 쓴다.
"""
struct PipeIL <: Component
    length_m::Float64
    area_m2::Float64
    hydraulic_diameter_m::Float64
    added_length_m::Float64
    roughness_term::Float64
    laminar_reynolds::Float64
    turbulent_reynolds::Float64
    shape_factor::Float64
    dynamic_compressibility::Bool
    fluid_inertia::Bool
    initial_pressure_Pa::Float64
    initial_mass_flow_kg_s::Float64
    fluid::IsothermalLiquidFluid
end

function PipeIL(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1128, added_length_m=1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, dynamic_compressibility=true,
        fluid_inertia=false, initial_pressure_Pa=101325, initial_mass_flow_kg_s=0)
    length_m = positive_liquid_parameter(length_m, :length_m)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    hydraulic_diameter_m = positive_liquid_parameter(hydraulic_diameter_m, :hydraulic_diameter_m)
    added_length_m = liquid_parameter(added_length_m, :added_length_m)
    if added_length_m < 0
        throw(ArgumentError("added_length_m must be nonnegative"))
    end
    roughness_m = positive_liquid_parameter(roughness_m, :roughness_m)
    laminar_reynolds = positive_liquid_parameter(laminar_reynolds, :laminar_reynolds)
    turbulent_reynolds = liquid_parameter(turbulent_reynolds, :turbulent_reynolds)
    if turbulent_reynolds <= laminar_reynolds
        throw(ArgumentError("turbulent_reynolds must be greater than laminar_reynolds"))
    end
    shape_factor = positive_liquid_parameter(shape_factor, :shape_factor)
    dynamic_compressibility = liquid_flag(dynamic_compressibility, :dynamic_compressibility)
    fluid_inertia = liquid_flag(fluid_inertia, :fluid_inertia)
    if fluid_inertia && !dynamic_compressibility
        throw(ArgumentError("fluid_inertia needs dynamic_compressibility"))
    end
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_mass_flow_kg_s = liquid_parameter(initial_mass_flow_kg_s, :initial_mass_flow_kg_s)
    # Haaland 식의 거칠기 항 (ε/(3.7 D_h))^1.11.
    roughness_term = (roughness_m / hydraulic_diameter_m / 3.7)^1.11
    return PipeIL(length_m, area_m2, hydraulic_diameter_m, added_length_m, roughness_term, laminar_reynolds,
        turbulent_reynolds, shape_factor, dynamic_compressibility, fluid_inertia, initial_pressure_Pa,
        initial_mass_flow_kg_s, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::PipeIL, port_parameters)
    fluid = port_parameters[1]
    if component.dynamic_compressibility && component.initial_pressure_Pa < fluid.minimum_pressure_Pa
        throw(ArgumentError("PipeIL initial_pressure_Pa must be at least the minimum valid pressure"))
    end
    return PipeIL(component.length_m, component.area_m2, component.hydraulic_diameter_m, component.added_length_m,
        component.roughness_term, component.laminar_reynolds, component.turbulent_reynolds, component.shape_factor,
        component.dynamic_compressibility, component.fluid_inertia, component.initial_pressure_Pa,
        component.initial_mass_flow_kg_s, fluid)
end

port_domains(::PipeIL) = (IsothermalLiquid, IsothermalLiquid)

function component_states(component::PipeIL)
    if component.fluid_inertia
        return 3
    end
    if component.dynamic_compressibility
        return 1
    end
    return 0
end

function component_internals(component::PipeIL)
    if component.fluid_inertia
        return 0
    end
    if component.dynamic_compressibility
        return 2
    end
    return 1
end

is_linear(component::PipeIL) = component.fluid_inertia
has_state_dependent_coefficients(component::PipeIL) = component.dynamic_compressibility && !component.fluid_inertia

function initial_states(component::PipeIL)
    if component.fluid_inertia
        return [component.initial_pressure_Pa, component.initial_mass_flow_kg_s, -component.initial_mass_flow_kg_s]
    end
    if component.dynamic_compressibility
        return [component.initial_pressure_Pa]
    end
    return Float64[]
end

pipe_volume_m3(component::PipeIL) = component.area_m2 * component.length_m
pipe_friction_length_m(component::PipeIL) = component.length_m + component.added_length_m

@inline function evaluate!(residual, jacobian, component::PipeIL, view, point, mode)
    if component.fluid_inertia
        # 포트 유량이 상태이므로 대수 미지수에 대한 편미분은 0이다.
        add_flow!(residual, view, 1, state(point, view, 2))
        add_flow!(residual, view, 2, state(point, view, 3))
        return nothing
    end
    if component.dynamic_compressibility
        return evaluate_compressible_pipe!(residual, jacobian, component, view, point)
    end
    return evaluate_rigid_pipe!(residual, jacobian, component, view, point)
end

# 압축성 없음: 내부 미지수 ṁ, 식 p_A − p_B − Δp(ṁ, ρ(p̄), L + L_add) = 0.
@inline function evaluate_rigid_pipe!(residual, jacobian, component::PipeIL, view, point)
    mass_flow_kg_s = internal(point, view, 1)
    evaluate_through_source!(residual, view, mass_flow_kg_s)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)

    pressure_a_Pa = across(point, view, 1)
    pressure_b_Pa = across(point, view, 2)
    mean_pressure_Pa = (pressure_a_Pa + pressure_b_Pa) / 2
    density_kg_m3 = liquid_density(component.fluid, mean_pressure_Pa)
    loss_Pa, flow_slope, density_slope = pipe_friction_loss(component, mass_flow_kg_s, density_kg_m3,
        pipe_friction_length_m(component))
    add_equation!(residual, view, 1, pressure_a_Pa - pressure_b_Pa - loss_Pa)

    # ∂/∂p_A = 1 − (∂Δp/∂ρ) ρ′(p̄)/2, ∂/∂p_B = −1 − (∂Δp/∂ρ) ρ′(p̄)/2.
    row = view.internals[1]
    density_term = density_slope * liquid_density_slope(component.fluid, mean_pressure_Pa) / 2
    add_jacobian!(jacobian, row, port_node(view, 1), 1.0 - density_term)
    add_jacobian!(jacobian, row, port_node(view, 2), -1.0 - density_term)
    add_jacobian!(jacobian, row, view.internals[1], -flow_slope)
    return nothing
end

# 압축성 있음, 관성 없음: 내부 미지수 ṁ_A, ṁ_B, 식 p_X − p_I − Δp(ṁ_X, ρ(p_I), (L + L_add)/2) = 0.
@inline function evaluate_compressible_pipe!(residual, jacobian, component::PipeIL, view, point)
    pressure_inside_Pa = state(point, view, 1)
    density_kg_m3 = liquid_density(component.fluid, pressure_inside_Pa)
    half_length_m = pipe_friction_length_m(component) / 2
    for port in 1:2
        mass_flow_kg_s = internal(point, view, port)
        node = port_node(view, port)
        column = view.internals[port]
        add_flow!(residual, view, port, mass_flow_kg_s)
        add_jacobian!(jacobian, node, column, 1.0)

        loss_Pa, flow_slope, _ = pipe_friction_loss(component, mass_flow_kg_s, density_kg_m3, half_length_m)
        add_equation!(residual, view, port, across(point, view, port) - pressure_inside_Pa - loss_Pa)
        add_jacobian!(jacobian, column, node, 1.0)
        add_jacobian!(jacobian, column, column, -flow_slope)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::PipeIL, view, point, mode)
    if !component.dynamic_compressibility
        return nothing
    end
    fluid = component.fluid
    pressure_inside_Pa = state(point, view, 1)
    capacity = pipe_volume_m3(component) * liquid_density_derivative(fluid, pressure_inside_Pa)
    if !component.fluid_inertia
        dx[view.states[1]] = (internal(point, view, 1) + internal(point, view, 2)) / capacity
        return nothing
    end

    # 관성: (L/(2S)) dṁ_X/dt = p_X − p_I − Δp(ṁ_X, ρ(p_I), (L + L_add)/2).
    density_kg_m3 = liquid_density(fluid, pressure_inside_Pa)
    half_length_m = pipe_friction_length_m(component) / 2
    inertance = component.length_m / (2 * component.area_m2)
    flow_a_kg_s = state(point, view, 2)
    flow_b_kg_s = state(point, view, 3)
    loss_a_Pa, _, _ = pipe_friction_loss(component, flow_a_kg_s, density_kg_m3, half_length_m)
    loss_b_Pa, _, _ = pipe_friction_loss(component, flow_b_kg_s, density_kg_m3, half_length_m)
    dx[view.states[1]] = (flow_a_kg_s + flow_b_kg_s) / capacity
    dx[view.states[2]] = (across(point, view, 1) - pressure_inside_Pa - loss_a_Pa) / inertance
    dx[view.states[3]] = (across(point, view, 2) - pressure_inside_Pa - loss_b_Pa) / inertance
    return nothing
end
