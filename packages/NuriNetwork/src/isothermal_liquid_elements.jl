# 등온 액체의 저장조, 막음, 유동 저항과 체적실 방정식을 조립한다.
# 포트로 들어가는 질량 유량 ṁ [kg/s]는 절점에서 부품 안으로 들어가는 방향이 양이다.

# 두 포트 저항의 ṁ_A = −ṁ_B = ṁ(p_A, p_B)를 더하고, 편미분 ∂ṁ/∂p_A, ∂ṁ/∂p_B를 두 보존식에 더한다.
@inline function evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_b)
    evaluate_through_source!(residual, view, mass_flow_kg_s)
    node_a = port_node(view, 1)
    node_b = port_node(view, 2)
    add_jacobian!(jacobian, node_a, node_a, slope_a)
    add_jacobian!(jacobian, node_a, node_b, slope_b)
    add_jacobian!(jacobian, node_b, node_a, -slope_a)
    add_jacobian!(jacobian, node_b, node_b, -slope_b)
    return nothing
end

"""
    ReservoirIL(; pressure_spec=:atmospheric, reservoir_pressure_Pa=101325, pressure_input=false)

포트 A의 압력을 정한다: p_A = p_res. 포트로 들어가는 질량 유량은 내부 미지수다.
`pressure_spec`이 `:atmospheric`이면 p_res = p_atm (액체 물성), `:specified`이면 p_res = reservoir_pressure_Pa다.
`pressure_input = true`이면 입력 u [Pa]로 p_res = max(u, p_min)이다.
검사: 지정 압력 ≥ p_min.
"""
struct ReservoirIL <: Component
    pressure_spec::Symbol
    reservoir_pressure_Pa::Float64
    pressure_input::Bool
    fluid::IsothermalLiquidFluid
end

function ReservoirIL(; pressure_spec=:atmospheric, reservoir_pressure_Pa=101325, pressure_input=false)
    pressure_spec = liquid_choice(pressure_spec, :pressure_spec, (:atmospheric, :specified))
    reservoir_pressure_Pa = positive_liquid_parameter(reservoir_pressure_Pa, :reservoir_pressure_Pa)
    pressure_input = liquid_flag(pressure_input, :pressure_input)
    return ReservoirIL(pressure_spec, reservoir_pressure_Pa, pressure_input, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::ReservoirIL, port_parameters)
    fluid = port_parameters[1]
    if !component.pressure_input && component.pressure_spec === :specified
        if component.reservoir_pressure_Pa < fluid.minimum_pressure_Pa
            throw(ArgumentError("reservoir_pressure_Pa must be at least the minimum valid pressure"))
        end
    end
    return ReservoirIL(component.pressure_spec, component.reservoir_pressure_Pa, component.pressure_input, fluid)
end

port_domains(::ReservoirIL) = (IsothermalLiquid,)
component_internals(::ReservoirIL) = 1
component_inputs(component::ReservoirIL) = component.pressure_input ? 1 : 0
is_linear(component::ReservoirIL) = !component.pressure_input

@inline function evaluate!(residual, jacobian, component::ReservoirIL, view, point, mode)
    if component.pressure_input
        pressure_Pa = max(input(point, view, 1), component.fluid.minimum_pressure_Pa)
    elseif component.pressure_spec === :atmospheric
        pressure_Pa = component.fluid.atmospheric_pressure_Pa
    else
        pressure_Pa = component.reservoir_pressure_Pa
    end
    return evaluate_across_source!(residual, jacobian, view, point, pressure_Pa)
end

"""
    CapIL()

포트 A를 막는다. 질량 유량은 0 kg/s다.
"""
struct CapIL <: Component end

port_domains(::CapIL) = (IsothermalLiquid,)
evaluate!(residual, jacobian, ::CapIL, view, point, mode) = nothing

"""
    InfiniteFlowResistanceIL()

포트 A와 B 사이의 질량 유량이 0 kg/s다.
"""
struct InfiniteFlowResistanceIL <: Component end

port_domains(::InfiniteFlowResistanceIL) = (IsothermalLiquid, IsothermalLiquid)
evaluate!(residual, jacobian, ::InfiniteFlowResistanceIL, view, point, mode) = nothing

"""
    LaminarLeakageIL(; cross_section_geometry=:circular, diameter_m=1e-3, inner_diameter_m=5e-4,
        outer_diameter_m=1e-3, width_m=1e-3, height_m=0.1, major_axis_m=1e-3, minor_axis_m=5e-4,
        side_length_m=1e-3, length_m=5, resistance_Pa_s_m3=1e9)

층류 누설: A에서 B로 흐르는 질량 유량은 ṁ = G (p_A − p_B) / (ν L) [kg/s]다.
단면 계수 G [m⁴]: 원 π d⁴/128, 고리 π (D⁴ − d⁴ − (D² − d²)²/ln(D/d))/128,
직사각형 w h³/12 (1 − 192 h/(w π⁵) tanh(π w/(2h))), 타원 π (a b)³/(64 (a² + b²)), 정삼각형 s⁴ √3/320.
`:custom`은 ṁ = ρ̄ (p_A − p_B)/R, ρ̄ = (ρ(p_A) + ρ(p_B))/2, R [Pa·s/m³]다.
검사: 치수 > 0, D > d, a > b, R > 0.
"""
struct LaminarLeakageIL <: Component
    cross_section_geometry::Symbol
    conductance_m_s::Float64
    resistance_Pa_s_m3::Float64
    geometry_m4::Float64
    length_m::Float64
    fluid::IsothermalLiquidFluid
end

function LaminarLeakageIL(; cross_section_geometry=:circular, diameter_m=1e-3, inner_diameter_m=5e-4,
        outer_diameter_m=1e-3, width_m=1e-3, height_m=0.1, major_axis_m=1e-3, minor_axis_m=5e-4,
        side_length_m=1e-3, length_m=5, resistance_Pa_s_m3=1e9)
    geometry = liquid_choice(cross_section_geometry, :cross_section_geometry,
        (:circular, :annular, :rectangular, :elliptical, :triangular, :custom))
    resistance_Pa_s_m3 = liquid_parameter(resistance_Pa_s_m3, :resistance_Pa_s_m3)
    length_m = liquid_parameter(length_m, :length_m)
    geometry_m4 = 0.0
    if geometry === :custom
        if resistance_Pa_s_m3 <= 0
            throw(ArgumentError("resistance_Pa_s_m3 must be positive"))
        end
    else
        if length_m <= 0
            throw(ArgumentError("length_m must be positive"))
        end
    end
    if geometry === :circular
        diameter_m = positive_liquid_parameter(diameter_m, :diameter_m)
        geometry_m4 = π * diameter_m^4 / 128
    elseif geometry === :annular
        inner_diameter_m = positive_liquid_parameter(inner_diameter_m, :inner_diameter_m)
        outer_diameter_m = liquid_parameter(outer_diameter_m, :outer_diameter_m)
        if outer_diameter_m <= inner_diameter_m
            throw(ArgumentError("outer_diameter_m must exceed inner_diameter_m"))
        end
        area_term_m4 = (outer_diameter_m^2 - inner_diameter_m^2)^2 / log(outer_diameter_m / inner_diameter_m)
        geometry_m4 = π * (outer_diameter_m^4 - inner_diameter_m^4 - area_term_m4) / 128
    elseif geometry === :rectangular
        width_m = positive_liquid_parameter(width_m, :width_m)
        height_m = positive_liquid_parameter(height_m, :height_m)
        correction = 1 - 192 * height_m / (width_m * π^5) * tanh(π * width_m / (2 * height_m))
        geometry_m4 = width_m * height_m^3 / 12 * correction
    elseif geometry === :elliptical
        minor_axis_m = positive_liquid_parameter(minor_axis_m, :minor_axis_m)
        major_axis_m = liquid_parameter(major_axis_m, :major_axis_m)
        if major_axis_m <= minor_axis_m
            throw(ArgumentError("major_axis_m must exceed minor_axis_m"))
        end
        geometry_m4 = π * (major_axis_m * minor_axis_m)^3 / (64 * (major_axis_m^2 + minor_axis_m^2))
    elseif geometry === :triangular
        side_length_m = positive_liquid_parameter(side_length_m, :side_length_m)
        geometry_m4 = side_length_m^4 * sqrt(3) / 320
    end
    component = LaminarLeakageIL(geometry, 0.0, resistance_Pa_s_m3, geometry_m4, length_m, DEFAULT_ISOTHERMAL_LIQUID)
    return with_domain_parameters(component, (DEFAULT_ISOTHERMAL_LIQUID, DEFAULT_ISOTHERMAL_LIQUID))
end

function with_domain_parameters(component::LaminarLeakageIL, port_parameters)
    fluid = port_parameters[1]
    # G/(ν L) [m·s]는 물성에 따라 정해진다.
    conductance_m_s = 0.0
    if component.cross_section_geometry !== :custom
        conductance_m_s = component.geometry_m4 / (fluid.kinematic_viscosity_m2_s * component.length_m)
    end
    return LaminarLeakageIL(component.cross_section_geometry, conductance_m_s, component.resistance_Pa_s_m3,
        component.geometry_m4, component.length_m, fluid)
end

port_domains(::LaminarLeakageIL) = (IsothermalLiquid, IsothermalLiquid)
is_linear(component::LaminarLeakageIL) = component.cross_section_geometry !== :custom

@inline function evaluate!(residual, jacobian, component::LaminarLeakageIL, view, point, mode)
    pressure_a_Pa = across(point, view, 1)
    pressure_b_Pa = across(point, view, 2)
    difference_Pa = pressure_a_Pa - pressure_b_Pa
    if component.cross_section_geometry !== :custom
        conductance = component.conductance_m_s
        mass_flow_kg_s = conductance * difference_Pa
        return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, conductance, -conductance)
    end
    fluid = component.fluid
    resistance = component.resistance_Pa_s_m3
    average_density = (liquid_density(fluid, pressure_a_Pa) + liquid_density(fluid, pressure_b_Pa)) / 2
    mass_flow_kg_s = average_density * difference_Pa / resistance
    # ∂ṁ/∂p_A = ρ̄/R + ρ′(p_A) Δp/(2R), ∂ṁ/∂p_B = −ρ̄/R + ρ′(p_B) Δp/(2R).
    slope_a = average_density / resistance + liquid_density_slope(fluid, pressure_a_Pa) * difference_Pa / (2 * resistance)
    slope_b = -average_density / resistance + liquid_density_slope(fluid, pressure_b_Pa) * difference_Pa / (2 * resistance)
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_b)
end

"""
    FlowResistanceIL(; nominal_pressure_drop_Pa=1000, nominal_mass_flow_kg_s=0.1, laminar_fraction=1e-3)

A에서 B로 흐르는 질량 유량 ṁ (내부 미지수)에 대해 p_A − p_B = k ṁ √(ṁ² + ṁ_lam²)다.
k = Δp_nom/ṁ_nom², ṁ_lam = (층류 비) ṁ_nom이다. 검사: 세 매개변수 > 0.
"""
struct FlowResistanceIL <: Component
    coefficient_Pa_s2_kg2::Float64
    laminar_mass_flow_kg_s::Float64

    function FlowResistanceIL(; nominal_pressure_drop_Pa=1000, nominal_mass_flow_kg_s=0.1, laminar_fraction=1e-3)
        nominal_pressure_drop_Pa = positive_liquid_parameter(nominal_pressure_drop_Pa, :nominal_pressure_drop_Pa)
        nominal_mass_flow_kg_s = positive_liquid_parameter(nominal_mass_flow_kg_s, :nominal_mass_flow_kg_s)
        laminar_fraction = positive_liquid_parameter(laminar_fraction, :laminar_fraction)
        coefficient = nominal_pressure_drop_Pa / nominal_mass_flow_kg_s^2
        return new(coefficient, laminar_fraction * nominal_mass_flow_kg_s)
    end
end

port_domains(::FlowResistanceIL) = (IsothermalLiquid, IsothermalLiquid)
component_internals(::FlowResistanceIL) = 1
is_linear(::FlowResistanceIL) = false

@inline function evaluate!(residual, jacobian, component::FlowResistanceIL, view, point, mode)
    mass_flow_kg_s = internal(point, view, 1)
    evaluate_through_source!(residual, view, mass_flow_kg_s)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)

    root = sqrt(mass_flow_kg_s^2 + component.laminar_mass_flow_kg_s^2)
    drop_Pa = component.coefficient_Pa_s2_kg2 * mass_flow_kg_s * root
    add_equation!(residual, view, 1, across_difference(point, view) - drop_Pa)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    # d(k ṁ √(ṁ² + ṁ_lam²))/dṁ = k (√(ṁ² + ṁ_lam²) + ṁ²/√(ṁ² + ṁ_lam²)).
    drop_slope = component.coefficient_Pa_s2_kg2 * (root + mass_flow_kg_s^2 / root)
    add_jacobian!(jacobian, view.internals[1], view.internals[1], -drop_slope)
    return nothing
end

"""
    LocalRestrictionIL(; restriction_type=:variable, restriction_area_m2=1e-3, minimum_area_m2=1e-10,
        maximum_area_m2=0.005, port_area_m2=Inf, discharge_coefficient=0.64, critical_reynolds=150,
        pressure_recovery=false)

국부 조임: A에서 B로 흐르는 질량 유량은
ṁ = Δp/(Δp² + Δp_c²)^(1/4) · √(2 ρ̄/(λ (1 − r²))) C_d S다.
Δp = p_A − p_B, ρ̄ = (ρ(p_A) + ρ(p_B))/2, S는 조임 면적 [m²], r = S/A_port (A_port = Inf이면 0),
Δp_c = π/4 · ρ̄/(2S) · (Re_c ν/C_d)²다. 압력 회복이 없으면 λ = 1, 있으면
λ = (√(1 − r²(1 − C_d²)) − C_d r)/(√(1 − r²(1 − C_d²)) + C_d r)다.
`:fixed`는 S = restriction_area_m2, `:variable`은 입력 u [m²]로 S = min(max(u, S_min), S_max)다.
검사: A_port, C_d, Re_c > 0; 고정 0 < S < A_port; 가변 0 < S_min ≤ S_max < A_port.
"""
struct LocalRestrictionIL <: Component
    variable_area::Bool
    restriction_area_m2::Float64
    minimum_area_m2::Float64
    maximum_area_m2::Float64
    port_area_m2::Float64
    discharge_coefficient::Float64
    critical_reynolds::Float64
    pressure_recovery::Bool
    fluid::IsothermalLiquidFluid
end

function LocalRestrictionIL(; restriction_type=:variable, restriction_area_m2=1e-3, minimum_area_m2=1e-10,
        maximum_area_m2=0.005, port_area_m2=Inf, discharge_coefficient=0.64, critical_reynolds=150,
        pressure_recovery=false)
    restriction_type = liquid_choice(restriction_type, :restriction_type, (:fixed, :variable))
    if !isa(port_area_m2, Real) || isnan(port_area_m2) || port_area_m2 <= 0
        throw(ArgumentError("port_area_m2 must be positive"))
    end
    port_area_m2 = Float64(port_area_m2)
    discharge_coefficient = positive_liquid_parameter(discharge_coefficient, :discharge_coefficient)
    critical_reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)
    pressure_recovery = liquid_flag(pressure_recovery, :pressure_recovery)
    restriction_area_m2 = liquid_parameter(restriction_area_m2, :restriction_area_m2)
    minimum_area_m2 = liquid_parameter(minimum_area_m2, :minimum_area_m2)
    maximum_area_m2 = liquid_parameter(maximum_area_m2, :maximum_area_m2)
    variable_area = restriction_type === :variable
    if variable_area
        if minimum_area_m2 <= 0
            throw(ArgumentError("minimum_area_m2 must be positive"))
        end
        if maximum_area_m2 < minimum_area_m2
            throw(ArgumentError("maximum_area_m2 must be at least minimum_area_m2"))
        end
        if maximum_area_m2 >= port_area_m2
            throw(ArgumentError("maximum_area_m2 must be less than port_area_m2"))
        end
    else
        if restriction_area_m2 <= 0
            throw(ArgumentError("restriction_area_m2 must be positive"))
        end
        if restriction_area_m2 >= port_area_m2
            throw(ArgumentError("restriction_area_m2 must be less than port_area_m2"))
        end
    end
    return LocalRestrictionIL(variable_area, restriction_area_m2, minimum_area_m2, maximum_area_m2, port_area_m2,
        discharge_coefficient, critical_reynolds, pressure_recovery, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::LocalRestrictionIL, port_parameters)
    return LocalRestrictionIL(component.variable_area, component.restriction_area_m2, component.minimum_area_m2,
        component.maximum_area_m2, component.port_area_m2, component.discharge_coefficient,
        component.critical_reynolds, component.pressure_recovery, port_parameters[1])
end

port_domains(::LocalRestrictionIL) = (IsothermalLiquid, IsothermalLiquid)
component_inputs(component::LocalRestrictionIL) = component.variable_area ? 1 : 0
is_linear(::LocalRestrictionIL) = false

@inline function evaluate!(residual, jacobian, component::LocalRestrictionIL, view, point, mode)
    fluid = component.fluid
    if component.variable_area
        area_m2 = min(max(input(point, view, 1), component.minimum_area_m2), component.maximum_area_m2)
    else
        area_m2 = component.restriction_area_m2
    end
    area_ratio = isinf(component.port_area_m2) ? 0.0 : area_m2 / component.port_area_m2
    discharge = component.discharge_coefficient
    loss_ratio = 1.0
    if component.pressure_recovery
        root = sqrt(1 - area_ratio^2 * (1 - discharge^2))
        loss_ratio = (root - discharge * area_ratio) / (root + discharge * area_ratio)
    end

    pressure_a_Pa = across(point, view, 1)
    pressure_b_Pa = across(point, view, 2)
    difference_Pa = pressure_a_Pa - pressure_b_Pa
    average_density = (liquid_density(fluid, pressure_a_Pa) + liquid_density(fluid, pressure_b_Pa)) / 2
    # Δp_c = c ρ̄, c = π/4 / (2S) (Re_c ν / C_d)².
    critical_factor = π / 4 / (2 * area_m2) * (component.critical_reynolds * fluid.kinematic_viscosity_m2_s / discharge)^2
    critical_Pa = critical_factor * average_density
    # ṁ = M Δp S_p^(−1/4) √ρ̄, M = √(2/(λ (1 − r²))) C_d S, S_p = Δp² + Δp_c².
    flow_factor = sqrt(2 / (loss_ratio * (1 - area_ratio^2))) * discharge * area_m2
    squared_sum = difference_Pa^2 + critical_Pa^2
    root_density = sqrt(average_density)
    mass_flow_kg_s = flow_factor * difference_Pa * squared_sum^(-1 / 4) * root_density

    # ∂ṁ/∂Δp = M √ρ̄ S_p^(−5/4) (S_p − Δp²/2).
    slope_difference = flow_factor * root_density * squared_sum^(-5 / 4) * (squared_sum - difference_Pa^2 / 2)
    # ∂ṁ/∂ρ̄ = M Δp S_p^(−5/4) (S_p/(2√ρ̄) − √ρ̄ c Δp_c / 2).
    slope_density = flow_factor * difference_Pa * squared_sum^(-5 / 4) *
        (squared_sum / (2 * root_density) - root_density * critical_factor * critical_Pa / 2)
    slope_a = slope_difference + slope_density * liquid_density_slope(fluid, pressure_a_Pa) / 2
    slope_b = -slope_difference + slope_density * liquid_density_slope(fluid, pressure_b_Pa) / 2
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_b)
end

"""
    ConstantVolumeChamberIL(; volume_m3=1e-3, initial_pressure_Pa=101325)

부피 V [m³]의 액체 압력 p (상태)를 포트 A에 둔다: p_A = p.
들어오는 질량 유량 ṁ (내부 미지수)에 대해 V (dρ/dp)(p) dp/dt = ṁ다. 검사: V > 0, 시작 압력 > 0.
"""
struct ConstantVolumeChamberIL <: Component
    volume_m3::Float64
    initial_pressure_Pa::Float64
    fluid::IsothermalLiquidFluid
end

function ConstantVolumeChamberIL(; volume_m3=1e-3, initial_pressure_Pa=101325)
    volume_m3 = positive_liquid_parameter(volume_m3, :volume_m3)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    return ConstantVolumeChamberIL(volume_m3, initial_pressure_Pa, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::ConstantVolumeChamberIL, port_parameters)
    return ConstantVolumeChamberIL(component.volume_m3, component.initial_pressure_Pa, port_parameters[1])
end

port_domains(::ConstantVolumeChamberIL) = (IsothermalLiquid,)
component_states(::ConstantVolumeChamberIL) = 1
component_internals(::ConstantVolumeChamberIL) = 1
has_state_dependent_coefficients(::ConstantVolumeChamberIL) = true
initial_states(component::ConstantVolumeChamberIL) = [component.initial_pressure_Pa]

@inline function evaluate!(residual, jacobian, ::ConstantVolumeChamberIL, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, component::ConstantVolumeChamberIL, view, point, mode)
    mass_flow_kg_s = internal(point, view, 1)
    pressure_Pa = state(point, view, 1)
    capacity = component.volume_m3 * liquid_density_derivative(component.fluid, pressure_Pa)
    dx[view.states[1]] = mass_flow_kg_s / capacity
    return nothing
end
