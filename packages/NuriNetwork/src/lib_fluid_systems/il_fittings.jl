# 등온 액체 이음 (Simscape Fluids Isothermal Liquid): Local Resistance (IL), Elbow (IL), Area Change (IL).
# 포트 A에서 B로 흐르는 질량 유량 ṁ [kg/s]이 양이고 Δp = p_A − p_B [Pa], ρ̄ = (ρ(p_A) + ρ(p_B))/2다.
# 식의 편미분은 이중수 (`LocalDual`)로 계산한다.

# 두 포트 압력 이중수 (p_A, p_B)와 평균 밀도 이중수 ρ̄를 만든다.
@inline function liquid_port_duals(fluid, view, point)
    pressure_a, pressure_b = seed_duals((across(point, view, 1), across(point, view, 2)))
    mean_density = (liquid_density_dual(fluid, pressure_a) + liquid_density_dual(fluid, pressure_b)) / 2
    return pressure_a, pressure_b, mean_density
end

# ṁ(p_A, p_B) 이중수를 두 보존식에 더한다.
@inline function stamp_liquid_flow_dual!(residual, jacobian, view, mass_flow)
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow.value, mass_flow.partials[1], mass_flow.partials[2])
end

# 내부 미지수 ṁ와 식 하나 (equation(p_A, p_B, ṁ) = 0)를 가진 두 포트 이음을 조립한다.
@inline function stamp_liquid_internal_flow!(residual, jacobian, view, mass_flow_kg_s, equation)
    evaluate_through_source!(residual, view, mass_flow_kg_s)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    columns = (port_node(view, 1), port_node(view, 2), view.internals[1])
    stamp_dual_rows!(residual, jacobian, (view.internals[1],), columns, (equation,))
    return nothing
end

# Newton 걸음 뒤의 |ṁ|이 flow_limit를 넘으면 걸음을 줄여 |ṁ| = flow_limit로 만든다.
@inline function limit_flow_magnitude!(step, index, flow, flow_limit)
    new_flow = flow - step[index]
    if abs(new_flow) > flow_limit
        step[index] = flow - sign(new_flow) * flow_limit
    end
    return nothing
end

# 암시 꼴 (Δp − Δp(ṁ))은 ṁ = 0 근처 기울기가 작아 첫 Newton 걸음이 아주 크다.
# 새 |ṁ|을 max(2|ṁ|, S √(2 ρ |Δp|), ṁ_c)로 자른다. Δp는 걸음 전후 중 큰 값, ṁ_c = Re_c ν ρ S/D다.
function limit_liquid_implicit_flow_step!(step, view, p, fluid, area_m2, diameter_m, critical_reynolds)
    index = view.internals[1]
    old_drop = across(p, view, 1) - across(p, view, 2)
    new_drop = old_drop - (node_value(step, view, 1) - node_value(step, view, 2))
    drop = max(abs(old_drop), abs(new_drop))
    density = fluid.density_kg_m3
    critical_flow = critical_reynolds * fluid.kinematic_viscosity_m2_s * density * area_m2 / diameter_m
    flow = internal(p, view, 1)
    flow_limit = max(2 * abs(flow), area_m2 * sqrt(2 * density * drop), critical_flow)
    limit_flow_magnitude!(step, index, flow, flow_limit)
    return nothing
end

"""
    LocalResistanceIL(; loss_spec=:constant, forward_loss_coefficient=1, reverse_loss_coefficient=1,
        reynolds_table=(-500, -200, -100, -50, -40, -30, -20, -10, 10, 20, 30, 40, 50, 100, 200, 500, 1000, 2000),
        loss_table=(0.65, 0.75, 0.9, 1.15, 1.35, 1.65, 2.3, 3.1, 4, 2.7, 1.8, 1.46, 1.3, 0.9, 0.65, 0.42, 0.3, 0.2),
        area_m2=1e-3, critical_reynolds=150)

손실 계수 K로 정한 국부 저항이다. 수력 직경 D_h = √(4S/π) [m]다.

- `:constant`: K = K_BA + (K_AB − K_BA)/2 · (tanh(3Δp/Δp_cr) + 1),
  Δp_cr = ρ̄/2 · K_cr (ν Re_cr/D_h)², K_cr = (K_AB + K_BA)/2,
  ṁ = S √(2ρ̄/K) Δp/(Δp² + Δp_cr²)^(1/4).
- `:tabulated`: 같은 ṁ 식에 K = K(Re) (선형 보간, 표 밖은 끝값)와 K_cr = K(Re_cr)을 쓴다.
  Re = ṁ D_h/(S ν ρ̄)는 흐름 방향의 부호를 가지므로 ṁ이 내부 미지수다. 표가 Re ≥ 0만 있으면 K(−Re) = K(Re)로 잇는다.
검사: S, K_AB, K_BA, Re_cr > 0; 표는 순증가 Re, 양의 K.
"""
struct LocalResistanceIL <: Component
    tabulated::Bool
    forward_loss_coefficient::Float64
    reverse_loss_coefficient::Float64
    critical_loss_coefficient::Float64
    reynolds_table::Vector{Float64}
    loss_table::Vector{Float64}
    area_m2::Float64
    hydraulic_diameter_m::Float64
    critical_reynolds::Float64
    fluid::IsothermalLiquidFluid
end

function LocalResistanceIL(; loss_spec=:constant, forward_loss_coefficient=1, reverse_loss_coefficient=1,
        reynolds_table=(-500, -200, -100, -50, -40, -30, -20, -10, 10, 20, 30, 40, 50, 100, 200, 500, 1000, 2000),
        loss_table=(0.65, 0.75, 0.9, 1.15, 1.35, 1.65, 2.3, 3.1, 4, 2.7, 1.8, 1.46, 1.3, 0.9, 0.65, 0.42, 0.3, 0.2),
        area_m2=1e-3, critical_reynolds=150)
    loss_spec = liquid_choice(loss_spec, :loss_spec, (:constant, :tabulated))
    forward_loss_coefficient = positive_liquid_parameter(forward_loss_coefficient, :forward_loss_coefficient)
    reverse_loss_coefficient = positive_liquid_parameter(reverse_loss_coefficient, :reverse_loss_coefficient)
    reynolds_table, loss_table = check_fitting_table(reynolds_table, loss_table, :reynolds_table, :loss_table)
    if any(coefficient -> coefficient <= 0, loss_table)
        throw(ArgumentError("loss_table must be positive"))
    end
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    critical_reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)
    hydraulic_diameter_m = sqrt(4 * area_m2 / π)
    reynolds_table, loss_table = mirror_fitting_table(reynolds_table, loss_table)
    # 층류 전이 압력을 정하는 손실 계수 K_cr.
    if loss_spec === :tabulated
        critical_loss_coefficient = fitting_table_lookup(reynolds_table, loss_table, critical_reynolds)
    else
        critical_loss_coefficient = (forward_loss_coefficient + reverse_loss_coefficient) / 2
    end
    return LocalResistanceIL(loss_spec === :tabulated, forward_loss_coefficient, reverse_loss_coefficient,
        critical_loss_coefficient, reynolds_table, loss_table, area_m2, hydraulic_diameter_m, critical_reynolds,
        DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::LocalResistanceIL, port_parameters)
    return LocalResistanceIL(component.tabulated, component.forward_loss_coefficient,
        component.reverse_loss_coefficient, component.critical_loss_coefficient, component.reynolds_table,
        component.loss_table, component.area_m2, component.hydraulic_diameter_m, component.critical_reynolds, port_parameters[1])
end

port_domains(::LocalResistanceIL) = (IsothermalLiquid, IsothermalLiquid)
component_internals(component::LocalResistanceIL) = component.tabulated ? 1 : 0
is_linear(::LocalResistanceIL) = false

function limit_newton_step!(component::LocalResistanceIL, view, p, step)
    if component.tabulated
        limit_liquid_implicit_flow_step!(step, view, p, component.fluid, component.area_m2,
            component.hydraulic_diameter_m, component.critical_reynolds)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::LocalResistanceIL, view, point, mode)
    if component.tabulated
        return evaluate_tabulated_resistance!(residual, jacobian, component, view, point)
    end
    fluid = component.fluid
    pressure_a, pressure_b, mean_density = liquid_port_duals(fluid, view, point)
    difference = pressure_a - pressure_b
    forward = component.forward_loss_coefficient
    reverse = component.reverse_loss_coefficient
    critical_pressure = fitting_critical_pressure(mean_density, component.critical_loss_coefficient, fluid.kinematic_viscosity_m2_s,
        component.critical_reynolds, component.hydraulic_diameter_m)
    # 흐름 방향에 따라 K_AB와 K_BA를 tanh로 잇는다.
    loss = reverse + (forward - reverse) / 2 * (tanh(3 * difference / critical_pressure) + 1)
    mass_flow = fitting_mass_flow(difference, mean_density, component.area_m2, loss, critical_pressure)
    return stamp_liquid_flow_dual!(residual, jacobian, view, mass_flow)
end

@inline function evaluate_tabulated_resistance!(residual, jacobian, component::LocalResistanceIL, view, point)
    fluid = component.fluid
    pressure_a, pressure_b, mass_flow = seed_duals((across(point, view, 1), across(point, view, 2),
        internal(point, view, 1)))
    mean_density = (liquid_density_dual(fluid, pressure_a) + liquid_density_dual(fluid, pressure_b)) / 2
    area_m2 = component.area_m2
    diameter_m = component.hydraulic_diameter_m
    # Re = ṁ D_h/(S μ), μ = ν ρ̄. 부호는 흐름 방향이다.
    dynamic_viscosity = fluid.kinematic_viscosity_m2_s * mean_density
    reynolds = mass_flow * diameter_m / (area_m2 * dynamic_viscosity)
    loss = fitting_table_lookup(component.reynolds_table, component.loss_table, reynolds)
    critical_pressure = fitting_critical_pressure(mean_density, component.critical_loss_coefficient,
        fluid.kinematic_viscosity_m2_s, component.critical_reynolds, diameter_m)
    equation = tabulated_fitting_residual(mass_flow, pressure_a - pressure_b, mean_density, area_m2, loss,
        critical_pressure)
    return stamp_liquid_internal_flow!(residual, jacobian, view, mass_flow.value, equation)
end

"""
    ElbowIL(; elbow_type=:smooth, diameter_m=0.01, angle_deg=90, critical_reynolds=150)

지름 d [m]인 엘보다. S = π d²/4, f_T = Crane 표 (d)다.

- `:smooth` (부드럽게 굽음): K = 30 f_T C_angle, C_angle = 0.0148 θ − 3.9716·10⁻⁵ θ² (θ [deg]).
- `:miter` (꺾임): K = f_T · (Crane 꺾임 표 (θ)), 표는 θ = 0, 15, …, 90°에서 2, 4, 8, 15, 25, 40, 60이다.

ṁ = S √(2ρ̄/K) Δp/(Δp² + Δp_cr²)^(1/4), Δp_cr = ρ̄/2 · K (ν Re_cr/d)².
검사: d, Re_cr > 0, 0 < θ ≤ 90.
"""
struct ElbowIL <: Component
    area_m2::Float64
    diameter_m::Float64
    loss_coefficient::Float64
    critical_reynolds::Float64
    fluid::IsothermalLiquidFluid
end

function ElbowIL(; elbow_type=:smooth, diameter_m=0.01, angle_deg=90, critical_reynolds=150)
    elbow_type = liquid_choice(elbow_type, :elbow_type, (:smooth, :miter))
    diameter_m = positive_liquid_parameter(diameter_m, :diameter_m)
    angle_deg = check_liquid_angle(angle_deg, :angle_deg, 90)
    critical_reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)
    loss_coefficient = elbow_loss_coefficient(elbow_type, diameter_m, angle_deg)
    area_m2 = π * diameter_m^2 / 4
    return ElbowIL(area_m2, diameter_m, loss_coefficient, critical_reynolds, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::ElbowIL, port_parameters)
    return ElbowIL(component.area_m2, component.diameter_m, component.loss_coefficient, component.critical_reynolds,
        port_parameters[1])
end

port_domains(::ElbowIL) = (IsothermalLiquid, IsothermalLiquid)
is_linear(::ElbowIL) = false

@inline function evaluate!(residual, jacobian, component::ElbowIL, view, point, mode)
    fluid = component.fluid
    pressure_a, pressure_b, mean_density = liquid_port_duals(fluid, view, point)
    loss = component.loss_coefficient
    critical_pressure = fitting_critical_pressure(mean_density, loss, fluid.kinematic_viscosity_m2_s,
        component.critical_reynolds, component.diameter_m)
    mass_flow = fitting_mass_flow(pressure_a - pressure_b, mean_density, component.area_m2, loss, critical_pressure)
    return stamp_liquid_flow_dual!(residual, jacobian, view, mass_flow)
end

"""
    AreaChangeIL(; loss_spec=:sudden, area_a_m2=0.02, area_b_m2=0.01, cone_angle_deg=30,
        expansion_correction=1, contraction_correction=1,
        reynolds_table=(10, 20, 30, 40, 50, 100, 200, 500, 1000, 2000),
        contraction_loss_table=(5, 2.7, 1.8, 1.46, 1.3, 0.9, 0.65, 0.42, 0.3, 0.2),
        expansion_loss_table=(3.1, 2.3, 1.65, 1.35, 1.15, 0.9, 0.75, 0.65, 0.9, 0.65), critical_reynolds=150)

단면이 S_A에서 S_B로 바뀌는 이음이다. S_R = min(S_A, S_B), R = S_R/max(S_A, S_B), D_h = √(4S_R/π).
ṁ (내부 미지수)에 대해

    p_A − p_B = ṁ²/(2ρ̄) (1/S_B² − 1/S_A²) + K/(2ρ̄ S_R²) · ṁ √(ṁ² + ṁ_th²),  ṁ_th = Re_cr ν ρ̄ S_R/D_h

첫 항은 Bernoulli 압력 회복이다. A→B가 축소 (S_A > S_B)이면 K_AB = K_c, K_BA = K_e, 아니면 반대다.
`:sudden`과 `:gradual`은 손실 계수를 흐름 방향으로 잇는다: K = K_BA + (K_AB − K_BA)/2 · (tanh(3ṁ/ṁ_th) + 1).

- `:sudden`: K_c = C_c/2 · (1 − R), K_e = C_e (1 − R)².
- `:gradual` (원뿔 각 θ): θ ≤ 45°이면 K_c = 0.8 C_c sin(θ/2)(1 − R), K_e = 2.6 C_e sin(θ/2)(1 − R)²,
  θ > 45°이면 K_c = C_c/2 · √(sin(θ/2)) (1 − R), K_e = C_e (1 − R)².
- `:tabulated`: K = K(Re) (선형 보간, 표 밖은 끝값), Re = ṁ D_h/(S_R ν ρ̄)는 부호를 가진다.
  Re ≥ Re₁에서 K_AB 표, Re ≤ −Re₁에서 K_BA 표, |Re| < Re₁ (Re₁은 표의 첫 Re)에서는 두 표의 첫 값을 직선으로 잇는다.
검사: S_A, S_B, C_c, C_e, Re_cr > 0, S_A ≠ S_B, 0 < θ ≤ 180; 표는 순증가하는 양의 Re, 양의 K.
"""
struct AreaChangeIL <: Component
    tabulated::Bool
    contraction_from_a::Bool
    area_a_m2::Float64
    area_b_m2::Float64
    contraction_loss::Float64
    expansion_loss::Float64
    signed_reynolds_table::Vector{Float64}
    signed_loss_table::Vector{Float64}
    critical_reynolds::Float64
    fluid::IsothermalLiquidFluid
end

function AreaChangeIL(; loss_spec=:sudden, area_a_m2=0.02, area_b_m2=0.01, cone_angle_deg=30,
        expansion_correction=1, contraction_correction=1,
        reynolds_table=(10, 20, 30, 40, 50, 100, 200, 500, 1000, 2000),
        contraction_loss_table=(5, 2.7, 1.8, 1.46, 1.3, 0.9, 0.65, 0.42, 0.3, 0.2),
        expansion_loss_table=(3.1, 2.3, 1.65, 1.35, 1.15, 0.9, 0.75, 0.65, 0.9, 0.65), critical_reynolds=150)
    loss_spec = liquid_choice(loss_spec, :loss_spec, (:sudden, :gradual, :tabulated))
    area_a_m2 = positive_liquid_parameter(area_a_m2, :area_a_m2)
    area_b_m2 = positive_liquid_parameter(area_b_m2, :area_b_m2)
    if area_a_m2 == area_b_m2
        throw(ArgumentError("area_a_m2 and area_b_m2 must differ"))
    end
    cone_angle_deg = check_liquid_angle(cone_angle_deg, :cone_angle_deg, 180)
    expansion_correction = positive_liquid_parameter(expansion_correction, :expansion_correction)
    contraction_correction = positive_liquid_parameter(contraction_correction, :contraction_correction)
    reynolds_table, contraction_loss_table = check_fitting_table(reynolds_table, contraction_loss_table,
        :reynolds_table, :contraction_loss_table)
    _, expansion_loss_table = check_fitting_table(reynolds_table, expansion_loss_table, :reynolds_table,
        :expansion_loss_table)
    if reynolds_table[1] <= 0
        throw(ArgumentError("reynolds_table must be positive"))
    end
    if any(coefficient -> coefficient <= 0, contraction_loss_table)
        throw(ArgumentError("contraction_loss_table must be positive"))
    end
    if any(coefficient -> coefficient <= 0, expansion_loss_table)
        throw(ArgumentError("expansion_loss_table must be positive"))
    end
    critical_reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)

    # 면적비 R = S_작은/S_큰.
    ratio = min(area_a_m2, area_b_m2) / max(area_a_m2, area_b_m2)
    half_angle_sine = sin(deg2rad(cone_angle_deg) / 2)
    if loss_spec === :gradual
        if cone_angle_deg <= 45
            contraction_loss = 0.8 * contraction_correction * half_angle_sine * (1 - ratio)
            expansion_loss = 2.6 * expansion_correction * half_angle_sine * (1 - ratio)^2
        else
            contraction_loss = contraction_correction / 2 * sqrt(half_angle_sine) * (1 - ratio)
            expansion_loss = expansion_correction * (1 - ratio)^2
        end
    else
        contraction_loss = contraction_correction / 2 * (1 - ratio)
        expansion_loss = expansion_correction * (1 - ratio)^2
    end
    contraction_from_a = area_a_m2 > area_b_m2
    if contraction_from_a
        signed_reynolds_table, signed_loss_table = signed_fitting_table(reynolds_table, contraction_loss_table,
            expansion_loss_table)
    else
        signed_reynolds_table, signed_loss_table = signed_fitting_table(reynolds_table, expansion_loss_table,
            contraction_loss_table)
    end
    return AreaChangeIL(loss_spec === :tabulated, contraction_from_a, area_a_m2, area_b_m2, contraction_loss,
        expansion_loss, signed_reynolds_table, signed_loss_table, critical_reynolds, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::AreaChangeIL, port_parameters)
    return AreaChangeIL(component.tabulated, component.contraction_from_a, component.area_a_m2, component.area_b_m2,
        component.contraction_loss, component.expansion_loss, component.signed_reynolds_table,
        component.signed_loss_table, component.critical_reynolds,
        port_parameters[1])
end

port_domains(::AreaChangeIL) = (IsothermalLiquid, IsothermalLiquid)
component_internals(::AreaChangeIL) = 1

"""
    area_change_loss(law, mass_flow, dynamic_viscosity, threshold_flow)

단면 변화의 손실 계수 K다. 표 모드는 부호 있는 Re = ṁ D_h/(S_R μ)의 표, 나머지는 tanh(3ṁ/ṁ_th) 이음이다.
등온 액체와 열액체가 함께 쓴다. 인자는 이중수다.
"""
function area_change_loss(law::AreaChangeIL, mass_flow, dynamic_viscosity, threshold_flow)
    if law.tabulated
        small_area_m2 = min(law.area_a_m2, law.area_b_m2)
        diameter_m = sqrt(4 * small_area_m2 / π)
        reynolds = mass_flow * diameter_m / (small_area_m2 * dynamic_viscosity)
        return fitting_table_lookup(law.signed_reynolds_table, law.signed_loss_table, reynolds)
    end
    if law.contraction_from_a
        forward_loss = law.contraction_loss
        reverse_loss = law.expansion_loss
    else
        forward_loss = law.expansion_loss
        reverse_loss = law.contraction_loss
    end
    return reverse_loss + (forward_loss - reverse_loss) / 2 * (tanh(3 * mass_flow / threshold_flow) + 1)
end
is_linear(::AreaChangeIL) = false

function limit_newton_step!(component::AreaChangeIL, view, p, step)
    small_area_m2 = min(component.area_a_m2, component.area_b_m2)
    limit_liquid_implicit_flow_step!(step, view, p, component.fluid, small_area_m2, sqrt(4 * small_area_m2 / π),
        component.critical_reynolds)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::AreaChangeIL, view, point, mode)
    fluid = component.fluid
    pressure_a, pressure_b, mass_flow = seed_duals((across(point, view, 1), across(point, view, 2),
        internal(point, view, 1)))
    mean_density = (liquid_density_dual(fluid, pressure_a) + liquid_density_dual(fluid, pressure_b)) / 2
    small_area_m2 = min(component.area_a_m2, component.area_b_m2)
    diameter_m = sqrt(4 * small_area_m2 / π)
    dynamic_viscosity = fluid.kinematic_viscosity_m2_s * mean_density
    # 흐름 방향을 가르는 문턱 유량 ṁ_th = Re_cr μ S_R/D_h.
    threshold_flow = component.critical_reynolds * dynamic_viscosity * small_area_m2 / diameter_m

    loss = area_change_loss(component, mass_flow, dynamic_viscosity, threshold_flow)

    # Bernoulli 압력 회복 ṁ²/(2ρ̄) (1/S_B² − 1/S_A²)와 손실.
    recovery = mass_flow^2 / (2 * mean_density) * (1 / component.area_b_m2^2 - 1 / component.area_a_m2^2)
    loss_drop = loss / (2 * mean_density * small_area_m2^2) * mass_flow * sqrt(mass_flow^2 + threshold_flow^2)
    equation = pressure_a - pressure_b - recovery - loss_drop
    return stamp_liquid_internal_flow!(residual, jacobian, view, mass_flow.value, equation)
end
