# 열액체 이음 (Simscape Fluids Thermal Liquid): Local Resistance (TL), Elbow (TL), Area Change (TL).
# 질량 유량 식은 등온 액체 이음 (il_fittings.jl)과 같고, 밀도와 동점성 계수는 두 포트 풍상 온도의 값의 평균이다.
# 단열이다: Φ_A + Φ_B = 0. 포트 대류는 열액체 공통 식 (`evaluate_port_convection!`)을 쓴다.
# 내부 미지수: (1) A로 들어가는 ṁ, (2) Φ_A, (3) Φ_B, (4) 부품 안 내부 에너지 u_I, (5) T_cA, (6) T_cB.

# 두 포트의 대류 열전도 계수가 다른 정상 두 포트 부품의 공통 식 (`evaluate_two_port_steady!`와 같은 식).
@inline function evaluate_tl_fitting_ports!(residual, jacobian, fluid, conductance_a, conductance_b, view, point)
    mass_flow_kg_s = internal(point, view, 1)
    energy_a_W = internal(point, view, 2)
    energy_b_W = internal(point, view, 3)
    inner_energy_J_kg = internal(point, view, 4)
    temperature_a_K = internal(point, view, 5)
    temperature_b_K = internal(point, view, 6)
    columns = view.internals

    # 질량 보존: ṁ_A = ṁ, ṁ_B = −ṁ. 에너지 보존: Φ_A, Φ_B.
    add_flow!(residual, view, 1, mass_flow_kg_s)
    add_flow!(residual, view, 3, -mass_flow_kg_s)
    add_flow!(residual, view, 2, energy_a_W)
    add_flow!(residual, view, 4, energy_b_W)
    add_jacobian!(jacobian, port_node(view, 1), columns[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 3), columns[1], -1.0)
    add_jacobian!(jacobian, port_node(view, 2), columns[2], 1.0)
    add_jacobian!(jacobian, port_node(view, 4), columns[3], 1.0)

    columns_a = ConvectionColumns(columns[1], columns[2], columns[5], columns[4])
    evaluate_port_convection!(residual, jacobian, fluid, conductance_a, view, point, columns_a, 1.0,
        mass_flow_kg_s, energy_a_W, temperature_a_K, inner_energy_J_kg, columns[3], columns[5], 1, 2)
    columns_b = ConvectionColumns(columns[1], columns[3], columns[6], columns[4])
    evaluate_port_convection!(residual, jacobian, fluid, conductance_b, view, point, columns_b, -1.0,
        -mass_flow_kg_s, energy_b_W, temperature_b_K, inner_energy_J_kg, columns[4], columns[6], 3, 4)
    # 단열: Φ_A + Φ_B = 0.
    add_energy_balance!(residual, jacobian, view, point, 0.0)
    return nothing
end

"""
    tl_valid_property_dual(lookup, fluid, pressure, temperature)

물성 표 조회 `lookup(fluid, T, p)`의 이중수다. p와 T는 유효 범위 [p_min, p_max], [T_min, T_max]로 자르고,
잘린 쪽의 편미분은 0이다. 해는 유효 범위 안에 있으므로 Newton 반복 중 범위 밖 시도점의 음의 밀도만 막는다.
"""
@inline function tl_valid_property_dual(lookup, fluid, pressure, temperature)
    used_pressure = clamp(pressure.value, fluid.minimum_pressure_Pa, fluid.maximum_pressure_Pa)
    used_temperature = clamp(temperature.value, fluid.minimum_temperature_K, fluid.maximum_temperature_K)
    property = lookup(fluid, used_temperature, used_pressure)
    pressure_change = pressure - pressure.value
    temperature_change = temperature - temperature.value
    value = zero(pressure) + property.value
    if used_pressure == pressure.value
        value += property.slope_p * pressure_change
    end
    if used_temperature == temperature.value
        value += property.slope_T * temperature_change
    end
    return value
end

# 유량 법칙에 쓰는 이중수 (p_A, p_B, ṁ, T_cA, T_cB)와 평균 밀도 ρ̄, 평균 동점성 계수 ν̄.
@inline function tl_fitting_duals(fluid, view, point)
    pressure_a, pressure_b, mass_flow, temperature_a, temperature_b = seed_duals((across(point, view, 1),
        across(point, view, 3), internal(point, view, 1), internal(point, view, 5), internal(point, view, 6)))
    density_a = tl_valid_property_dual(tl_density, fluid, pressure_a, temperature_a)
    density_b = tl_valid_property_dual(tl_density, fluid, pressure_b, temperature_b)
    viscosity_a = tl_valid_property_dual(tl_kinematic_viscosity, fluid, pressure_a, temperature_a)
    viscosity_b = tl_valid_property_dual(tl_kinematic_viscosity, fluid, pressure_b, temperature_b)
    mean_density = (density_a + density_b) / 2
    mean_viscosity = (viscosity_a + viscosity_b) / 2
    return pressure_a, pressure_b, mass_flow, mean_density, mean_viscosity
end

# 식 1 (유량 법칙)의 이중수를 행 1에 더한다.
@inline function stamp_tl_flow_law!(residual, jacobian, view, equation)
    columns = (port_node(view, 1), port_node(view, 3), view.internals[1], view.internals[5], view.internals[6])
    stamp_dual_rows!(residual, jacobian, (view.internals[1],), columns, (equation,))
    return nothing
end

"""
    LocalResistanceTL(; loss_spec=:constant, forward_loss_coefficient=1, reverse_loss_coefficient=1,
        reynolds_table=(-500, -200, -100, -50, -40, -30, -20, -10, 10, 20, 30, 40, 50, 100, 200, 500, 1000, 2000),
        loss_table=(0.65, 0.75, 0.9, 1.15, 1.35, 1.65, 2.3, 3.1, 4, 2.7, 1.8, 1.46, 1.3, 0.9, 0.65, 0.42, 0.3, 0.2),
        area_m2=1e-3, critical_reynolds=150)

열액체 국부 저항이다. 질량 유량 식은 `LocalResistanceIL`과 같고 ρ̄, ν̄는 두 포트 풍상 온도에서의 값의 평균이다.

- `:constant`: ṁ = S √(2ρ̄/K) Δp/(Δp² + Δp_cr²)^(1/4), K = K_BA + (K_AB − K_BA)/2 · (tanh(3Δp/Δp_cr) + 1),
  Δp_cr = ρ̄/2 · (K_AB + K_BA)/2 · (ν̄ Re_cr/D_h)², D_h = √(4S/π).
- `:tabulated`: Δp = K(Re)/(2ρ̄S²) · ṁ √(ṁ² + ṁ_cr²), Re = ṁ D_h/(S ν̄ ρ̄), ṁ_cr = Re_cr ν̄ ρ̄ S/D_h.
단열이다: Φ_A + Φ_B = 0. 포트 대류 면적은 S다. 검사는 `LocalResistanceIL`과 같다.
"""
struct LocalResistanceTL <: Component
    law::LocalResistanceIL
    fluid::ThermalLiquidFluid
end

function LocalResistanceTL(; keywords...)
    return LocalResistanceTL(LocalResistanceIL(; keywords...), DEFAULT_THERMAL_LIQUID)
end

with_domain_parameters(component::LocalResistanceTL, port_parameters) = LocalResistanceTL(component.law, port_parameters[1])

"""
    ElbowTL(; elbow_type=:smooth, diameter_m=0.01, angle_deg=90, critical_reynolds=150)

열액체 엘보다. 손실 계수와 질량 유량 식은 `ElbowIL`과 같고 ρ̄, ν̄는 두 포트 풍상 온도에서의 값의 평균이다.
단열이다: Φ_A + Φ_B = 0. 포트 대류 면적은 π d²/4다.
"""
struct ElbowTL <: Component
    law::ElbowIL
    fluid::ThermalLiquidFluid
end

ElbowTL(; keywords...) = ElbowTL(ElbowIL(; keywords...), DEFAULT_THERMAL_LIQUID)
with_domain_parameters(component::ElbowTL, port_parameters) = ElbowTL(component.law, port_parameters[1])

"""
    AreaChangeTL(; loss_spec=:sudden, area_a_m2=0.02, area_b_m2=0.01, cone_angle_deg=30, expansion_correction=1,
        contraction_correction=1, reynolds_table=(10, 20, 30, 40, 50, 100, 200, 500, 1000, 2000),
        contraction_loss_table=(5, 2.7, 1.8, 1.46, 1.3, 0.9, 0.65, 0.42, 0.3, 0.2),
        expansion_loss_table=(3.1, 2.3, 1.65, 1.35, 1.15, 0.9, 0.75, 0.65, 0.9, 0.65), critical_reynolds=150)

열액체 단면 변화다. 압력 식과 손실 계수는 `AreaChangeIL`과 같고 ρ̄, ν̄는 두 포트 풍상 온도에서의 값의 평균이다.
단열이다: Φ_A + Φ_B = 0. 포트 대류 면적은 A가 S_A, B가 S_B다.
"""
struct AreaChangeTL <: Component
    law::AreaChangeIL
    fluid::ThermalLiquidFluid
end

AreaChangeTL(; keywords...) = AreaChangeTL(AreaChangeIL(; keywords...), DEFAULT_THERMAL_LIQUID)
with_domain_parameters(component::AreaChangeTL, port_parameters) = AreaChangeTL(component.law, port_parameters[1])

const TLFitting = Union{LocalResistanceTL, ElbowTL, AreaChangeTL}

port_domains(::TLFitting) = TL_TWO_PORTS
port_node_suffixes(::TLFitting) = TL_TWO_PORT_SUFFIXES
component_internals(::TLFitting) = 6
is_linear(::TLFitting) = false
function limit_newton_step!(component::TLFitting, view, p, step)
    limit_two_port_steady_step!(step, component.fluid, view)
    if tl_fitting_implicit(component.law)
        limit_implicit_flow_step!(step, component, view, p)
    end
    return nothing
end

# 암시 꼴 법칙 (Δp − Δp(ṁ))은 ṁ = 0 근처 기울기가 작아 첫 Newton 걸음이 아주 크다.
tl_fitting_implicit(law::LocalResistanceIL) = law.tabulated
tl_fitting_implicit(::ElbowIL) = false
tl_fitting_implicit(::AreaChangeIL) = true

tl_fitting_small_area(law::LocalResistanceIL) = law.area_m2
tl_fitting_small_area(law::AreaChangeIL) = min(law.area_a_m2, law.area_b_m2)

# 새 |ṁ|을 max(2|ṁ|, S √(2 ρ |Δp|), ṁ_c)로 자른다. Δp는 걸음 전후 중 큰 값, ṁ_c는 임계 Re 유량이다.
function limit_implicit_flow_step!(step, component::TLFitting, view, p)
    fluid = component.fluid
    law = component.law
    index = view.internals[1]
    pressure_a = across(p, view, 1)
    pressure_b = across(p, view, 3)
    new_drop = (pressure_a - node_value(step, view, 1)) - (pressure_b - node_value(step, view, 3))
    drop = max(abs(pressure_a - pressure_b), abs(new_drop))
    used_pressure = clamp(pressure_a, fluid.minimum_pressure_Pa, fluid.maximum_pressure_Pa)
    used_temperature = clamp(internal(p, view, 5), fluid.minimum_temperature_K, fluid.maximum_temperature_K)
    density = tl_density(fluid, used_temperature, used_pressure).value
    viscosity = tl_kinematic_viscosity(fluid, used_temperature, used_pressure).value
    area_m2 = tl_fitting_small_area(law)
    diameter_m = sqrt(4 * area_m2 / π)
    critical_flow = law.critical_reynolds * viscosity * density * area_m2 / diameter_m
    flow = internal(p, view, 1)
    flow_limit = max(2 * abs(flow), area_m2 * sqrt(2 * density * drop), critical_flow)
    new_flow = flow - step[index]
    if abs(new_flow) > flow_limit
        step[index] = flow - sign(new_flow) * flow_limit
    end
    return nothing
end
initial_internals(component::TLFitting) = two_port_steady_start(component.fluid)

# 포트 A, B의 대류 면적 [m²].
tl_fitting_port_areas(component::LocalResistanceTL) = (component.law.area_m2, component.law.area_m2)
tl_fitting_port_areas(component::ElbowTL) = (component.law.area_m2, component.law.area_m2)
tl_fitting_port_areas(component::AreaChangeTL) = (component.law.area_a_m2, component.law.area_b_m2)

@inline function evaluate!(residual, jacobian, component::TLFitting, view, point, mode)
    fluid = component.fluid
    area_a_m2, area_b_m2 = tl_fitting_port_areas(component)
    evaluate_tl_fitting_ports!(residual, jacobian, fluid, port_conductance(fluid, area_a_m2),
        port_conductance(fluid, area_b_m2), view, point)
    pressure_a, pressure_b, mass_flow, mean_density, mean_viscosity = tl_fitting_duals(fluid, view, point)
    equation = tl_fitting_flow_law(component.law, pressure_a, pressure_b, mass_flow, mean_density, mean_viscosity)
    stamp_tl_flow_law!(residual, jacobian, view, equation)
    return nothing
end

"""
    tl_fitting_flow_law(law, pressure_a, pressure_b, mass_flow, mean_density, mean_viscosity)

열액체 이음의 유량 법칙 잔차 (식 1)다. 명시 꼴 (일정 계수 국부 저항, 엘보)은 ṁ − ṁ(Δp) [kg/s],
암시 꼴 (표 국부 저항, 단면 변화)은 Δp − Δp(ṁ) [Pa]다. 인자는 이중수다.
"""
function tl_fitting_flow_law(law::LocalResistanceIL, pressure_a, pressure_b, mass_flow, mean_density, mean_viscosity)
    area_m2 = law.area_m2
    diameter_m = law.hydraulic_diameter_m
    if law.tabulated
        dynamic_viscosity = mean_viscosity * mean_density
        reynolds = mass_flow * diameter_m / (area_m2 * dynamic_viscosity)
        loss = fitting_table_lookup(law.reynolds_table, law.loss_table, reynolds)
        critical_flow = law.critical_reynolds * dynamic_viscosity * area_m2 / diameter_m
        drop = loss / (2 * mean_density * area_m2^2) * mass_flow * sqrt(mass_flow^2 + critical_flow^2)
        return pressure_a - pressure_b - drop
    end
    forward = law.forward_loss_coefficient
    reverse = law.reverse_loss_coefficient
    difference = pressure_a - pressure_b
    critical_pressure = mean_density / 2 * (forward + reverse) / 2 * (mean_viscosity * law.critical_reynolds / diameter_m)^2
    loss = reverse + (forward - reverse) / 2 * (tanh(3 * difference / critical_pressure) + 1)
    return mass_flow - fitting_mass_flow(difference, mean_density, area_m2, loss, critical_pressure)
end

function tl_fitting_flow_law(law::ElbowIL, pressure_a, pressure_b, mass_flow, mean_density, mean_viscosity)
    loss = law.loss_coefficient
    critical_pressure = mean_density / 2 * loss * (mean_viscosity * law.critical_reynolds / law.diameter_m)^2
    return mass_flow - fitting_mass_flow(pressure_a - pressure_b, mean_density, law.area_m2, loss, critical_pressure)
end

function tl_fitting_flow_law(law::AreaChangeIL, pressure_a, pressure_b, mass_flow, mean_density, mean_viscosity)
    small_area_m2 = min(law.area_a_m2, law.area_b_m2)
    diameter_m = sqrt(4 * small_area_m2 / π)
    dynamic_viscosity = mean_viscosity * mean_density
    threshold_flow = law.critical_reynolds * dynamic_viscosity * small_area_m2 / diameter_m
    if law.tabulated
        reynolds_size = abs(mass_flow) * diameter_m / (small_area_m2 * dynamic_viscosity)
        contraction_loss = fitting_table_lookup(law.reynolds_table, law.contraction_loss_table, reynolds_size)
        expansion_loss = fitting_table_lookup(law.reynolds_table, law.expansion_loss_table, reynolds_size)
    else
        contraction_loss = law.contraction_loss
        expansion_loss = law.expansion_loss
    end
    if law.contraction_from_a
        forward_loss = contraction_loss
        reverse_loss = expansion_loss
    else
        forward_loss = expansion_loss
        reverse_loss = contraction_loss
    end
    loss = reverse_loss + (forward_loss - reverse_loss) / 2 * (tanh(3 * mass_flow / threshold_flow) + 1)
    recovery = mass_flow^2 / (2 * mean_density) * (1 / law.area_b_m2^2 - 1 / law.area_a_m2^2)
    loss_drop = loss / (2 * mean_density * small_area_m2^2) * mass_flow * sqrt(mass_flow^2 + threshold_flow^2)
    return pressure_a - pressure_b - recovery - loss_drop
end
