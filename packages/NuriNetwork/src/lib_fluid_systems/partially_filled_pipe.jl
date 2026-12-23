# 부분 충전 관 (Simscape Fluids Partially Filled Pipe (IL)).
# 원본은 보호된 파일이라 식은 PC의 Simscape 탐침 12개에서 찾았다 (docs/reports/501l-partially-filled-pipe-probe.md).
# 포트 A가 B보다 높이 차 H만큼 위에 있다. 입력 AL (포트 A 바깥 액위, AL > 0이면 A가 잠김), 출력은 관 수위 l [m]다.
# 상태: 수위 l. 내부 미지수: B로 들어가는 질량 유량 ṁ_B.
# 모드: 0 드러남 (부분 충전), 1 잠김, 2 드러남·넘침 (l ≥ H, ṁ_B > 0), 3 드러남·빈 관 (l ≤ 0, ṁ_B < 0).

"""
    PartiallyFilledPipeIL(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1128, elevation_drop_m=5,
        initial_level_m=5, gravity_m_s2=9.81, added_length_m=1, roughness_m=15e-6, laminar_reynolds=2000,
        turbulent_reynolds=4000, shape_factor=64, density_pressure_Pa=nothing)

수위가 바뀌는 관이다. 포트는 (A, B)이고 A가 높이 차 H = elevation_drop_m만큼 위다. 입력 AL [m] (A 바깥 액위),
출력 l [m] (관 수위). ṁ_A, ṁ_B는 관으로 들어오면 양이고 ṁ = −ṁ_B는 A에서 B로 흐르는 유량이다.

- 운동량 (모든 모드, 관성 없음): p_A − p_B + ρ₀ g l = f L_eff/D_h ṁ|ṁ|/(2 ρ̄ A²),
  L_eff = (L + L_add) max(l/H, 0.01), ρ̄ = (ρ(p_A) + ρ(p_B))/2.
- 마찰 계수: Re = |ṁ| D_h/(ρ̄ ν A), x = clamp((Re − Re_lam)/(Re_tur − Re_lam), 0, 1), s = 3x² − 2x³,
  f = (1 − s) K/Re + s f_H(Re), f_H = [−1.8 log₁₀(6.9/Re + (ε/(3.7 D_h))^1.11)]⁻² (두 값 모두 실제 Re).
- 질량: M = ρ₀ A (L/H) l. 모드 0이면 ṁ_A = 0, dl/dt = ṁ_B H/(ρ₀ A L).
  모드 1 (AL > 0)과 2 (넘침)는 ṁ_A = −ṁ_B, dl/dt = 0. 모드 3 (빈 관)은 ṁ_A = 0, dl/dt = 0
  (ṁ_B는 운동량 식으로 계속 흐른다. Simscape와 같이 질량이 보존되지 않는다).
- 모드 전환은 불연속이다: AL > 0이면 잠김, AL ≤ 0이면 드러남. 드러난 채 l ≥ H이고 ṁ_B > 0이면 넘침,
  l ≤ 0이고 ṁ_B < 0이면 빈 관.

ρ₀는 Simscape에서 시작 시각의 평균 압력 (p_A + p_B)/2의 밀도로 한 번 정해진다. Nuri는 그 압력을
density_pressure_Pa로 받는다 (nothing이면 액체 물성의 대기압).
검사: 길이, 면적, 수력 지름, 높이 차, g, 거칠기 ≥ 0, K > 0, 0 < Re_lam < Re_tur, 0 ≤ 시작 수위 ≤ H.
"""
struct PartiallyFilledPipeIL <: Component
    length_m::Float64
    area_m2::Float64
    hydraulic_diameter_m::Float64
    elevation_drop_m::Float64
    initial_level_m::Float64
    gravity_m_s2::Float64
    added_length_m::Float64
    roughness_m::Float64
    laminar_reynolds::Float64
    turbulent_reynolds::Float64
    shape_factor::Float64
    density_pressure_Pa::Union{Nothing, Float64}
    fluid::IsothermalLiquidFluid
end

function PartiallyFilledPipeIL(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1128, elevation_drop_m=5,
        initial_level_m=5, gravity_m_s2=9.81, added_length_m=1, roughness_m=15e-6, laminar_reynolds=2000,
        turbulent_reynolds=4000, shape_factor=64, density_pressure_Pa=nothing)
    length_m = positive_liquid_parameter(length_m, :length_m)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    hydraulic_diameter_m = positive_liquid_parameter(hydraulic_diameter_m, :hydraulic_diameter_m)
    elevation_drop_m = positive_liquid_parameter(elevation_drop_m, :elevation_drop_m)
    gravity_m_s2 = positive_liquid_parameter(gravity_m_s2, :gravity_m_s2)
    shape_factor = positive_liquid_parameter(shape_factor, :shape_factor)
    laminar_reynolds = positive_liquid_parameter(laminar_reynolds, :laminar_reynolds)
    turbulent_reynolds = liquid_parameter(turbulent_reynolds, :turbulent_reynolds)
    if turbulent_reynolds <= laminar_reynolds
        throw(ArgumentError("turbulent_reynolds must be greater than laminar_reynolds"))
    end
    added_length_m = liquid_parameter(added_length_m, :added_length_m)
    if added_length_m < 0
        throw(ArgumentError("added_length_m must be non-negative"))
    end
    roughness_m = liquid_parameter(roughness_m, :roughness_m)
    if roughness_m < 0
        throw(ArgumentError("roughness_m must be non-negative"))
    end
    initial_level_m = liquid_parameter(initial_level_m, :initial_level_m)
    if initial_level_m < 0
        throw(ArgumentError("initial_level_m must be non-negative"))
    end
    if initial_level_m > elevation_drop_m
        throw(ArgumentError("initial_level_m must not exceed elevation_drop_m"))
    end
    if !isnothing(density_pressure_Pa)
        density_pressure_Pa = positive_liquid_parameter(density_pressure_Pa, :density_pressure_Pa)
    end
    return PartiallyFilledPipeIL(length_m, area_m2, hydraulic_diameter_m, elevation_drop_m, initial_level_m,
        gravity_m_s2, added_length_m, roughness_m, laminar_reynolds, turbulent_reynolds, shape_factor,
        density_pressure_Pa, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::PartiallyFilledPipeIL, port_parameters)
    return PartiallyFilledPipeIL(component.length_m, component.area_m2, component.hydraulic_diameter_m,
        component.elevation_drop_m, component.initial_level_m, component.gravity_m_s2, component.added_length_m,
        component.roughness_m, component.laminar_reynolds, component.turbulent_reynolds, component.shape_factor,
        component.density_pressure_Pa, port_parameters[1])
end

port_domains(::PartiallyFilledPipeIL) = (IsothermalLiquid, IsothermalLiquid)
component_states(::PartiallyFilledPipeIL) = 1
component_internals(::PartiallyFilledPipeIL) = 1
component_inputs(::PartiallyFilledPipeIL) = 1
component_outputs(::PartiallyFilledPipeIL) = 1
is_linear(::PartiallyFilledPipeIL) = false
has_state_dependent_coefficients(::PartiallyFilledPipeIL) = true
initial_states(component::PartiallyFilledPipeIL) = [component.initial_level_m]

# 질량과 정수압에 쓰는 고정 밀도 ρ₀ [kg/m³].
function partially_filled_reference_density(component::PartiallyFilledPipeIL)
    pressure = component.density_pressure_Pa
    if isnothing(pressure)
        pressure = component.fluid.atmospheric_pressure_Pa
    end
    return liquid_density(component.fluid, pressure)
end

"""
    partially_filled_pipe_friction(component, mass_flow, mean_density, level, viscosity)

A에서 B로 흐르는 ṁ [kg/s]의 마찰 압력 손실 Δp_f = f L_eff/D_h ṁ|ṁ|/(2 ρ̄ A²) [Pa]다 (식은 `PartiallyFilledPipeIL`).
층류 부분은 K/Re를 곱해 K ν L_eff ṁ/(2 D_h² A)로 쓴다 (Re = 0에서도 정의된다). 이중수를 받는다.
ν [m²/s]를 빼면 액체 물성의 동점성 계수를 쓴다 (열액체 관은 관 상태의 ν = μ/ρ를 준다).
"""
function partially_filled_pipe_friction(component::PartiallyFilledPipeIL, mass_flow, mean_density, level,
        viscosity=component.fluid.kinematic_viscosity_m2_s)
    diameter = component.hydraulic_diameter_m
    area = component.area_m2
    # 유효 길이 L_eff = (L + L_add) max(l/H, 0.01).
    fill_fraction = max(level / component.elevation_drop_m, 0.01)
    effective_length = (component.length_m + component.added_length_m) * fill_fraction
    # 층류 손실 (K/Re) L_eff/D_h ṁ|ṁ|/(2 ρ̄ A²) = K ν L_eff ṁ/(2 D_h² A).
    laminar_drop = component.shape_factor * viscosity * effective_length * mass_flow / (2 * diameter^2 * area)
    reynolds = abs(mass_flow) * diameter / (mean_density * viscosity * area)
    blend = (dual_value(reynolds) - component.laminar_reynolds) / (component.turbulent_reynolds - component.laminar_reynolds)
    if blend <= 0
        return laminar_drop
    end
    # 전환 가중치 s = 3x² − 2x³ (x를 [0, 1]로 자른다).
    fraction = (reynolds - component.laminar_reynolds) / (component.turbulent_reynolds - component.laminar_reynolds)
    if blend >= 1
        fraction = one(fraction)
    end
    weight = 3 * fraction^2 - 2 * fraction^3
    # Haaland f_H = [−1.8 log₁₀(6.9/Re + (ε/(3.7 D_h))^1.11)]⁻².
    # log₁₀ y = ln y/ln 10 (이중수는 ln만 정의한다).
    haaland_argument = 6.9 / reynolds + (component.roughness_m / (3.7 * diameter))^1.11
    haaland = (-1.8 * log(haaland_argument) / log(10.0))^-2
    turbulent_drop = haaland * effective_length / diameter * mass_flow * abs(mass_flow) / (2 * mean_density * area^2)
    return (1 - weight) * laminar_drop + weight * turbulent_drop
end

# 모드 1 (잠김)과 2 (넘침)는 A로 흐른다 (ṁ_A = −ṁ_B).
partially_filled_flows_through_a(mode) = mode in (1, 2)

@inline function evaluate!(residual, jacobian, component::PartiallyFilledPipeIL, view, point, mode)
    fluid = component.fluid
    level = state(point, view, 1)
    reference_density = partially_filled_reference_density(component)
    pressure_a, pressure_b, flow_b = seed_duals((across(point, view, 1), across(point, view, 2),
        internal(point, view, 1)))
    mean_density = (liquid_density_dual(fluid, pressure_a) + liquid_density_dual(fluid, pressure_b)) / 2
    # 운동량: p_A − p_B + ρ₀ g l − Δp_f(ṁ) = 0, ṁ = −ṁ_B.
    friction = partially_filled_pipe_friction(component, -flow_b, mean_density, level)
    momentum = pressure_a - pressure_b + reference_density * component.gravity_m_s2 * level - friction
    columns = (port_node(view, 1), port_node(view, 2), view.internals[1])
    stamp_dual_rows!(residual, jacobian, (view.internals[1],), columns, (momentum,))

    # 절점 보존식: B에는 ṁ_B, A에는 (잠김·넘침이면) −ṁ_B가 들어간다.
    flow_value = internal(point, view, 1)
    add_flow!(residual, view, 2, flow_value)
    add_jacobian!(jacobian, port_node(view, 2), view.internals[1], 1.0)
    if partially_filled_flows_through_a(mode)
        add_flow!(residual, view, 1, -flow_value)
        add_jacobian!(jacobian, port_node(view, 1), view.internals[1], -1.0)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::PartiallyFilledPipeIL, view, point, mode)
    rate = 0.0
    if mode == 0
        # ρ₀ A (L/H) dl/dt = ṁ_B.
        reference_density = partially_filled_reference_density(component)
        rate = internal(point, view, 1) * component.elevation_drop_m /
            (reference_density * component.area_m2 * component.length_m)
    end
    dx[view.states[1]] = rate
    return nothing
end

@inline function component_outputs!(y, component::PartiallyFilledPipeIL, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

# 감시 함수 세 개 (모두 상승 교차, 양수면 전환):
# (1) 잠김이면 −AL, 드러남이면 AL. (2) 모드 0이면 min(l − H, ṁ_B) (넘치기 시작), 모드 2이면 −ṁ_B (넘침 끝).
# (3) 모드 0이면 min(−l, −ṁ_B) (비기 시작), 모드 3이면 ṁ_B (다시 채움).
component_guards(::PartiallyFilledPipeIL) = 3
guard_directions(::PartiallyFilledPipeIL) = (1, 1, 1)

@inline function guards!(g, component::PartiallyFilledPipeIL, view, point, mode)
    submerged_level = input(point, view, 1)
    level = state(point, view, 1)
    flow_b = internal(point, view, 1)
    if mode == 1
        g[view.guards[1]] = -submerged_level
    else
        g[view.guards[1]] = submerged_level
    end
    g[view.guards[2]] = -1.0
    g[view.guards[3]] = -1.0
    if mode == 0
        g[view.guards[2]] = min(level - component.elevation_drop_m, flow_b)
        g[view.guards[3]] = min(-level, -flow_b)
    elseif mode == 2
        g[view.guards[2]] = -flow_b
    elseif mode == 3
        g[view.guards[3]] = flow_b
    end
    return nothing
end

function next_mode(::PartiallyFilledPipeIL, mode, guard)
    if guard == 1
        return mode == 1 ? 0 : 1
    end
    if guard == 2
        return mode == 0 ? 2 : 0
    end
    return mode == 0 ? 3 : 0
end
