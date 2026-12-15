# 유압 분야의 조임, 저항, 저항 관, 유체 관성, 막음 방정식을 조립한다.
# 두 포트 요소의 부피 유량 q [m³/s]는 A에서 B로 흐르는 방향이 양이고, Δp = p_A − p_B [Pa]다.

"""
    hydraulic_orifice_flow(fluid, area_m2, discharge_coefficient, laminar_spec, laminar_pressure_ratio,
        critical_reynolds, pressure_a_Pa, pressure_b_Pa)

조임을 지나는 부피 유량 q [m³/s]와 편미분 (∂q/∂p_A, ∂q/∂p_B)를 반환한다.

    q = C_d S √(2/ρ) Δp / (Δp² + p_cr²)^(1/4)

층류 전이 압력 p_cr는 `:pressure_ratio`이면 (p_A + p_B + 2 p_atm)/2 (1 − B_lam),
`:reynolds`이면 π/4 (Re_cr ν/C_d)² ρ/(2 S)다.
"""
function hydraulic_orifice_flow(fluid, area_m2, discharge_coefficient, laminar_spec, laminar_pressure_ratio,
        critical_reynolds, pressure_a_Pa, pressure_b_Pa)
    drop_Pa = pressure_a_Pa - pressure_b_Pa
    if laminar_spec === :pressure_ratio
        # 두 포트 절대 압력의 평균에 (1 − B_lam)을 곱한다.
        mean_absolute_Pa = (pressure_a_Pa + pressure_b_Pa + 2 * HYDRAULIC_ATMOSPHERIC_PRESSURE_PA) / 2
        transition_Pa = mean_absolute_Pa * (1 - laminar_pressure_ratio)
        transition_slope = (1 - laminar_pressure_ratio) / 2
    else
        velocity_scale = critical_reynolds * fluid.kinematic_viscosity_m2_s / discharge_coefficient
        transition_Pa = π / 4 * velocity_scale^2 * fluid.density_kg_m3 / (2 * area_m2)
        transition_slope = 0.0
    end
    gain = discharge_coefficient * area_m2 * sqrt(2 / fluid.density_kg_m3)
    squared_sum = drop_Pa^2 + transition_Pa^2
    flow_m3_s = gain * drop_Pa / squared_sum^(1 / 4)
    # ∂q/∂Δp = K (Δp²/2 + p_cr²)/(Δp² + p_cr²)^(5/4), ∂q/∂p_cr = −K Δp p_cr/(2 (Δp² + p_cr²)^(5/4)).
    power = squared_sum^(5 / 4)
    drop_slope = gain * (drop_Pa^2 / 2 + transition_Pa^2) / power
    transition_flow_slope = -gain * drop_Pa * transition_Pa / (2 * power)
    slope_a = drop_slope + transition_flow_slope * transition_slope
    slope_b = -drop_slope + transition_flow_slope * transition_slope
    return flow_m3_s, slope_a, slope_b
end

function orifice_laminar_parameters(laminar_spec, laminar_pressure_ratio, critical_reynolds)
    laminar_spec = liquid_choice(laminar_spec, :laminar_spec, (:pressure_ratio, :reynolds))
    laminar_pressure_ratio = liquid_parameter(laminar_pressure_ratio, :laminar_pressure_ratio)
    critical_reynolds = liquid_parameter(critical_reynolds, :critical_reynolds)
    if laminar_spec === :pressure_ratio
        if laminar_pressure_ratio <= 0 || laminar_pressure_ratio >= 1
            throw(ArgumentError("laminar_pressure_ratio must be in (0, 1)"))
        end
    end
    if laminar_spec === :reynolds
        if critical_reynolds <= 0
            throw(ArgumentError("critical_reynolds must be positive"))
        end
    end
    return laminar_spec, laminar_pressure_ratio, critical_reynolds
end

"""
    ConstantAreaHydraulicOrifice(; area_m2=1e-4, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)

넓이 S [m²]가 일정한 조임이다. 유량은 `hydraulic_orifice_flow`다.
검사: S, C_d > 0, `:pressure_ratio`이면 0 < B_lam < 1, `:reynolds`이면 Re_cr > 0.
"""
struct ConstantAreaHydraulicOrifice <: Component
    area_m2::Float64
    discharge_coefficient::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    fluid::HydraulicFluid
end

function ConstantAreaHydraulicOrifice(; area_m2=1e-4, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    discharge_coefficient = positive_liquid_parameter(discharge_coefficient, :discharge_coefficient)
    laminar_spec, laminar_pressure_ratio, critical_reynolds =
        orifice_laminar_parameters(laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return ConstantAreaHydraulicOrifice(area_m2, discharge_coefficient, laminar_spec, laminar_pressure_ratio,
        critical_reynolds, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(component::ConstantAreaHydraulicOrifice, port_parameters)
    return ConstantAreaHydraulicOrifice(component.area_m2, component.discharge_coefficient, component.laminar_spec,
        component.laminar_pressure_ratio, component.critical_reynolds, port_parameters[1])
end

port_domains(::ConstantAreaHydraulicOrifice) = (Hydraulic, Hydraulic)
is_linear(::ConstantAreaHydraulicOrifice) = false

@inline function evaluate!(residual, jacobian, component::ConstantAreaHydraulicOrifice, view, point, mode)
    flow_m3_s, slope_a, slope_b = hydraulic_orifice_flow(component.fluid, component.area_m2,
        component.discharge_coefficient, component.laminar_spec, component.laminar_pressure_ratio,
        component.critical_reynolds, across(point, view, 1), across(point, view, 2))
    return evaluate_liquid_flow!(residual, jacobian, view, flow_m3_s, slope_a, slope_b)
end

"""
    VariableAreaHydraulicOrifice(; discharge_coefficient=0.7, minimum_area_m2=1e-12, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12)

입력 u [m²]가 넓이를 정하는 조임이다. S = u (u > S_min) 또는 S_min이고, S_min = 0이면 1e-15 m²를 쓴다.
유량은 `hydraulic_orifice_flow`다. 검사: C_d > 0, S_min ≥ 0, 층류 매개변수는 고정 조임과 같다.
"""
struct VariableAreaHydraulicOrifice <: Component
    discharge_coefficient::Float64
    minimum_area_m2::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    fluid::HydraulicFluid
end

function VariableAreaHydraulicOrifice(; discharge_coefficient=0.7, minimum_area_m2=1e-12,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=12)
    discharge_coefficient = positive_liquid_parameter(discharge_coefficient, :discharge_coefficient)
    minimum_area_m2 = liquid_parameter(minimum_area_m2, :minimum_area_m2)
    if minimum_area_m2 < 0
        throw(ArgumentError("minimum_area_m2 must be nonnegative"))
    end
    if minimum_area_m2 == 0
        minimum_area_m2 = 1e-15
    end
    laminar_spec, laminar_pressure_ratio, critical_reynolds =
        orifice_laminar_parameters(laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return VariableAreaHydraulicOrifice(discharge_coefficient, minimum_area_m2, laminar_spec,
        laminar_pressure_ratio, critical_reynolds, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(component::VariableAreaHydraulicOrifice, port_parameters)
    return VariableAreaHydraulicOrifice(component.discharge_coefficient, component.minimum_area_m2,
        component.laminar_spec, component.laminar_pressure_ratio, component.critical_reynolds, port_parameters[1])
end

port_domains(::VariableAreaHydraulicOrifice) = (Hydraulic, Hydraulic)
component_inputs(::VariableAreaHydraulicOrifice) = 1
is_linear(::VariableAreaHydraulicOrifice) = false

@inline function evaluate!(residual, jacobian, component::VariableAreaHydraulicOrifice, view, point, mode)
    commanded_area_m2 = input(point, view, 1)
    area_m2 = commanded_area_m2 > component.minimum_area_m2 ? commanded_area_m2 : component.minimum_area_m2
    flow_m3_s, slope_a, slope_b = hydraulic_orifice_flow(component.fluid, area_m2,
        component.discharge_coefficient, component.laminar_spec, component.laminar_pressure_ratio,
        component.critical_reynolds, across(point, view, 1), across(point, view, 2))
    return evaluate_liquid_flow!(residual, jacobian, view, flow_m3_s, slope_a, slope_b)
end

"""
    LinearHydraulicResistance(; resistance_Pa_s_m3=10e9)

p_A − p_B = R q, R [Pa·s/m³] ≥ 0이다. A에서 B로 흐르는 q는 내부 미지수라서 R = 0도 쓸 수 있다.
"""
struct LinearHydraulicResistance <: Component
    resistance_Pa_s_m3::Float64

    function LinearHydraulicResistance(; resistance_Pa_s_m3=10e9)
        resistance_Pa_s_m3 = liquid_parameter(resistance_Pa_s_m3, :resistance_Pa_s_m3)
        if resistance_Pa_s_m3 < 0
            throw(ArgumentError("resistance_Pa_s_m3 must be nonnegative"))
        end
        return new(resistance_Pa_s_m3)
    end
end

port_domains(::LinearHydraulicResistance) = (Hydraulic, Hydraulic)
component_internals(::LinearHydraulicResistance) = 1

@inline function evaluate!(residual, jacobian, component::LinearHydraulicResistance, view, point, mode)
    flow_m3_s = internal(point, view, 1)
    evaluate_through_source!(residual, view, flow_m3_s)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    # 식 p_A − p_B − R q = 0.
    add_equation!(residual, view, 1, across_difference(point, view) - component.resistance_Pa_s_m3 * flow_m3_s)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], -component.resistance_Pa_s_m3)
    return nothing
end

"""
    FluidInertia(; area_m2=0.8e-4, length_m=1, initial_flow_rate_m3_s=0)

통로의 유체 관성이다. A에서 B로 흐르는 q (상태)에 대해 p_A − p_B = (ρ L/S) dq/dt다. 검사: S, L > 0.
"""
struct FluidInertia <: Component
    area_m2::Float64
    length_m::Float64
    initial_flow_rate_m3_s::Float64
    fluid::HydraulicFluid
end

function FluidInertia(; area_m2=0.8e-4, length_m=1, initial_flow_rate_m3_s=0)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    length_m = positive_liquid_parameter(length_m, :length_m)
    initial_flow_rate_m3_s = liquid_parameter(initial_flow_rate_m3_s, :initial_flow_rate_m3_s)
    return FluidInertia(area_m2, length_m, initial_flow_rate_m3_s, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(component::FluidInertia, port_parameters)
    return FluidInertia(component.area_m2, component.length_m, component.initial_flow_rate_m3_s, port_parameters[1])
end

port_domains(::FluidInertia) = (Hydraulic, Hydraulic)
component_states(::FluidInertia) = 1
initial_states(component::FluidInertia) = [component.initial_flow_rate_m3_s]

@inline function evaluate!(residual, jacobian, ::FluidInertia, view, point, mode)
    # q = x₁ (전도도 0의 흐름량 저장형).
    return evaluate_through_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, component::FluidInertia, view, point, mode)
    inertance = component.fluid.density_kg_m3 * component.length_m / component.area_m2
    dx[view.states[1]] = across_difference(point, view) / inertance
    return nothing
end

"""
    HydraulicCap()

포트 A를 막는다. 부피 유량은 0 m³/s다.
"""
struct HydraulicCap <: Component end

port_domains(::HydraulicCap) = (Hydraulic,)
evaluate!(residual, jacobian, ::HydraulicCap, view, point, mode) = nothing

"""
    InfiniteHydraulicResistance()

포트 A와 B 사이의 부피 유량이 0 m³/s다.
"""
struct InfiniteHydraulicResistance <: Component end

port_domains(::InfiniteHydraulicResistance) = (Hydraulic, Hydraulic)
evaluate!(residual, jacobian, ::InfiniteHydraulicResistance, view, point, mode) = nothing

"""
    HydraulicResistiveTube(; cross_section=:circular, diameter_m=0.01, area_m2=1e-4, hydraulic_diameter_m=1.12e-2,
        shape_factor=64, length_m=5, added_length_m=1, roughness_m=15e-6, laminar_reynolds=2000,
        turbulent_reynolds=4000)

마찰만 있는 관이다. 단면은 `:circular` (S = π d²/4, D_h = d) 또는 `:noncircular` (S, D_h)다.
A에서 B로 흐르는 q (내부 미지수)에 대해 p_A − p_B = Δp(ρ q, ρ, L + L_add)이고,
Δp는 Pipe (IL)과 같은 `pipe_friction_loss`다 (층류 ρ q ν f_s L/(2 D_h² S), 난류 ρ q |q| f L/(2 D_h S²),
Haaland f, Re = |q| D_h/(S ν), Re_lam과 Re_tur 사이 3차 이음).
검사: d 또는 S, D_h > 0, f_s, L > 0, L_add, ε ≥ 0, Re_lam > 0, Re_tur > Re_lam.
"""
struct HydraulicResistiveTube <: Component
    area_m2::Float64
    hydraulic_diameter_m::Float64
    shape_factor::Float64
    effective_length_m::Float64
    roughness_term::Float64
    laminar_reynolds::Float64
    turbulent_reynolds::Float64
    fluid::HydraulicFluid
end

function HydraulicResistiveTube(; cross_section=:circular, diameter_m=0.01, area_m2=1e-4, hydraulic_diameter_m=1.12e-2,
        shape_factor=64, length_m=5, added_length_m=1, roughness_m=15e-6, laminar_reynolds=2000,
        turbulent_reynolds=4000)
    cross_section = liquid_choice(cross_section, :cross_section, (:circular, :noncircular))
    if cross_section === :circular
        diameter_m = positive_liquid_parameter(diameter_m, :diameter_m)
        area_m2 = π * diameter_m^2 / 4
        hydraulic_diameter_m = diameter_m
    else
        area_m2 = positive_liquid_parameter(area_m2, :area_m2)
        hydraulic_diameter_m = positive_liquid_parameter(hydraulic_diameter_m, :hydraulic_diameter_m)
    end
    shape_factor = positive_liquid_parameter(shape_factor, :shape_factor)
    length_m = positive_liquid_parameter(length_m, :length_m)
    added_length_m = liquid_parameter(added_length_m, :added_length_m)
    if added_length_m < 0
        throw(ArgumentError("added_length_m must be nonnegative"))
    end
    roughness_m = liquid_parameter(roughness_m, :roughness_m)
    if roughness_m < 0
        throw(ArgumentError("roughness_m must be nonnegative"))
    end
    laminar_reynolds = positive_liquid_parameter(laminar_reynolds, :laminar_reynolds)
    turbulent_reynolds = liquid_parameter(turbulent_reynolds, :turbulent_reynolds)
    if turbulent_reynolds <= laminar_reynolds
        throw(ArgumentError("turbulent_reynolds must exceed laminar_reynolds"))
    end
    # Haaland 식의 거칠기 항 (ε/(3.7 D_h))^1.11.
    roughness_term = (roughness_m / (3.7 * hydraulic_diameter_m))^1.11
    return HydraulicResistiveTube(area_m2, hydraulic_diameter_m, shape_factor, length_m + added_length_m,
        roughness_term, laminar_reynolds, turbulent_reynolds, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(component::HydraulicResistiveTube, port_parameters)
    return HydraulicResistiveTube(component.area_m2, component.hydraulic_diameter_m, component.shape_factor,
        component.effective_length_m, component.roughness_term, component.laminar_reynolds,
        component.turbulent_reynolds, port_parameters[1])
end

port_domains(::HydraulicResistiveTube) = (Hydraulic, Hydraulic)
component_internals(::HydraulicResistiveTube) = 1
is_linear(::HydraulicResistiveTube) = false

@inline function evaluate!(residual, jacobian, component::HydraulicResistiveTube, view, point, mode)
    flow_m3_s = internal(point, view, 1)
    density_kg_m3 = component.fluid.density_kg_m3
    evaluate_through_source!(residual, view, flow_m3_s)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    # 질량 유량 ρ q로 Pipe (IL) 손실을 계산한다. dΔp/dq = ρ ∂Δp/∂ṁ.
    loss_Pa, mass_flow_slope, _ = pipe_friction_loss(component, density_kg_m3 * flow_m3_s, density_kg_m3,
        component.effective_length_m)
    add_equation!(residual, view, 1, across_difference(point, view) - loss_Pa)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], -density_kg_m3 * mass_flow_slope)
    return nothing
end
