# 유압 체적실: 고정 체적실 (단단한 벽, 탄성 벽), 가변 체적실, 피스톤 체적실.
# 체적실로 들어가는 부피 유량 q [m³/s]는 내부 미지수이고, 압력 p (상태)를 포트 A에 둔다: p_A = p.
# Simscape 유압 체적실과 같게 체적 변화율 dV/dt 항을 두지 않는다: q = (V/β_inst(p)) dp/dt.

"""
    ConstantVolumeHydraulicChamber(; chamber_specification=:volume, volume_m3=1e-4, diameter_m=0.01, length_m=1,
        wall_type=:rigid, pressure_diameter_coefficient_m_Pa=1.2e-12, time_constant_s=0.01,
        specific_heat_ratio=1.4, initial_pressure_Pa=0, initial_diameter_increase_m=0)

`:volume`은 체적 V, `:cylinder`는 지름 d, 길이 L의 원통 (V = π d² L/4)이다.
단단한 벽: q = (V/β_inst(p)) dp/dt. β_inst는 `hydraulic_bulk_modulus`다.
탄성 벽 (`:cylinder`만): 지름 증가 Δd (상태)가 p = Δd/K + (τ/K) dΔd/dt를 따른다 (K [m/Pa], τ [s]).
V(Δd) = π (d + Δd)² L/4이고 q = (V/β_inst) dp/dt + (π (d + Δd) L/2)(1 + p/β_inst) dΔd/dt다.
검사: V 또는 d, L > 0, 탄성 벽이면 K, τ > 0, k ≥ 1.
"""
struct ConstantVolumeHydraulicChamber <: Component
    volume_m3::Float64
    compliant::Bool
    diameter_m::Float64
    length_m::Float64
    pressure_diameter_coefficient_m_Pa::Float64
    time_constant_s::Float64
    specific_heat_ratio::Float64
    initial_pressure_Pa::Float64
    initial_diameter_increase_m::Float64
    fluid::HydraulicFluid
end

function ConstantVolumeHydraulicChamber(; chamber_specification=:volume, volume_m3=1e-4, diameter_m=0.01, length_m=1,
        wall_type=:rigid, pressure_diameter_coefficient_m_Pa=1.2e-12, time_constant_s=0.01,
        specific_heat_ratio=1.4, initial_pressure_Pa=0, initial_diameter_increase_m=0)
    chamber_specification = liquid_choice(chamber_specification, :chamber_specification, (:volume, :cylinder))
    wall_type = liquid_choice(wall_type, :wall_type, (:rigid, :compliant))
    compliant = false
    if chamber_specification === :volume
        volume_m3 = positive_liquid_parameter(volume_m3, :volume_m3)
    else
        diameter_m = positive_liquid_parameter(diameter_m, :diameter_m)
        length_m = positive_liquid_parameter(length_m, :length_m)
        volume_m3 = π * diameter_m^2 / 4 * length_m
        compliant = wall_type === :compliant
    end
    pressure_diameter_coefficient_m_Pa = liquid_parameter(pressure_diameter_coefficient_m_Pa,
        :pressure_diameter_coefficient_m_Pa)
    time_constant_s = liquid_parameter(time_constant_s, :time_constant_s)
    if compliant
        if pressure_diameter_coefficient_m_Pa <= 0
            throw(ArgumentError("pressure_diameter_coefficient_m_Pa must be positive"))
        end
        if time_constant_s <= 0
            throw(ArgumentError("time_constant_s must be positive"))
        end
    end
    specific_heat_ratio = specific_heat_ratio_parameter(specific_heat_ratio, Inf)
    initial_pressure_Pa = liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_diameter_increase_m = liquid_parameter(initial_diameter_increase_m, :initial_diameter_increase_m)
    return ConstantVolumeHydraulicChamber(volume_m3, compliant, Float64(diameter_m), Float64(length_m),
        pressure_diameter_coefficient_m_Pa, time_constant_s, specific_heat_ratio, initial_pressure_Pa,
        initial_diameter_increase_m, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(component::ConstantVolumeHydraulicChamber, port_parameters)
    return ConstantVolumeHydraulicChamber(component.volume_m3, component.compliant, component.diameter_m,
        component.length_m, component.pressure_diameter_coefficient_m_Pa, component.time_constant_s,
        component.specific_heat_ratio, component.initial_pressure_Pa, component.initial_diameter_increase_m,
        port_parameters[1])
end

port_domains(::ConstantVolumeHydraulicChamber) = (Hydraulic,)
component_states(component::ConstantVolumeHydraulicChamber) = component.compliant ? 2 : 1
component_internals(::ConstantVolumeHydraulicChamber) = 1
has_state_dependent_coefficients(::ConstantVolumeHydraulicChamber) = true

function initial_states(component::ConstantVolumeHydraulicChamber)
    if component.compliant
        return [component.initial_pressure_Pa, component.initial_diameter_increase_m]
    end
    return [component.initial_pressure_Pa]
end

@inline function evaluate!(residual, jacobian, ::ConstantVolumeHydraulicChamber, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, component::ConstantVolumeHydraulicChamber, view, point, mode)
    flow_m3_s = internal(point, view, 1)
    pressure_Pa = state(point, view, 1)
    bulk_modulus_Pa = hydraulic_bulk_modulus(component.fluid, pressure_Pa, component.specific_heat_ratio)
    if !component.compliant
        dx[view.states[1]] = flow_m3_s * bulk_modulus_Pa / component.volume_m3
        return nothing
    end
    # 탄성 벽: dΔd/dt = (K p − Δd)/τ.
    diameter_increase_m = state(point, view, 2)
    coefficient = component.pressure_diameter_coefficient_m_Pa
    diameter_rate = (coefficient * pressure_Pa - diameter_increase_m) / component.time_constant_s
    diameter_m = component.diameter_m + diameter_increase_m
    volume_m3 = π * diameter_m^2 / 4 * component.length_m
    # 벽이 넓어지며 받는 유량 (π (d + Δd) L/2)(1 + p/β_inst) dΔd/dt.
    expansion_flow = π * diameter_m / 2 * component.length_m * (1 + pressure_Pa / bulk_modulus_Pa) * diameter_rate
    dx[view.states[1]] = (flow_m3_s - expansion_flow) * bulk_modulus_Pa / volume_m3
    dx[view.states[2]] = diameter_rate
    return nothing
end

"""
    VariableHydraulicChamber(; dead_volume_m3=1e-4, specific_heat_ratio=1.4, initial_pressure_Pa=0)

입력 u [m³]가 체적을 정한다: V = V_dead + u (u > 0) 또는 V_dead. q = (V/β_inst(p)) dp/dt.
검사: V_dead > 0, 1 ≤ k < 2.
"""
struct VariableHydraulicChamber <: Component
    dead_volume_m3::Float64
    specific_heat_ratio::Float64
    initial_pressure_Pa::Float64
    fluid::HydraulicFluid
end

function VariableHydraulicChamber(; dead_volume_m3=1e-4, specific_heat_ratio=1.4, initial_pressure_Pa=0)
    dead_volume_m3 = positive_liquid_parameter(dead_volume_m3, :dead_volume_m3)
    specific_heat_ratio = specific_heat_ratio_parameter(specific_heat_ratio, 2.0)
    initial_pressure_Pa = liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    return VariableHydraulicChamber(dead_volume_m3, specific_heat_ratio, initial_pressure_Pa, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(component::VariableHydraulicChamber, port_parameters)
    return VariableHydraulicChamber(component.dead_volume_m3, component.specific_heat_ratio,
        component.initial_pressure_Pa, port_parameters[1])
end

port_domains(::VariableHydraulicChamber) = (Hydraulic,)
component_states(::VariableHydraulicChamber) = 1
component_internals(::VariableHydraulicChamber) = 1
component_inputs(::VariableHydraulicChamber) = 1
has_state_dependent_coefficients(::VariableHydraulicChamber) = true
initial_states(component::VariableHydraulicChamber) = [component.initial_pressure_Pa]

@inline function evaluate!(residual, jacobian, ::VariableHydraulicChamber, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, component::VariableHydraulicChamber, view, point, mode)
    commanded_volume_m3 = input(point, view, 1)
    volume_m3 = component.dead_volume_m3
    if commanded_volume_m3 > 0
        volume_m3 += commanded_volume_m3
    end
    pressure_Pa = state(point, view, 1)
    bulk_modulus_Pa = hydraulic_bulk_modulus(component.fluid, pressure_Pa, component.specific_heat_ratio)
    dx[view.states[1]] = internal(point, view, 1) * bulk_modulus_Pa / volume_m3
    return nothing
end

"""
    HydraulicPistonChamber(; piston_area_m2=5e-4, initial_position_m=0, orientation=:positive, dead_volume_m3=1e-4,
        specific_heat_ratio=1.4, initial_pressure_Pa=0)

입력 u [m]가 피스톤 변위다. V = max(V_dead + S (x₀ + s u), V_dead), s는 방향 (+1, −1)이다.
q = (V/β_inst(p)) dp/dt. 검사: S, V_dead > 0, x₀ ≥ 0, 1 ≤ k < 2.
"""
struct HydraulicPistonChamber <: Component
    piston_area_m2::Float64
    initial_position_m::Float64
    orientation::Float64
    dead_volume_m3::Float64
    specific_heat_ratio::Float64
    initial_pressure_Pa::Float64
    fluid::HydraulicFluid
end

function HydraulicPistonChamber(; piston_area_m2=5e-4, initial_position_m=0, orientation=:positive,
        dead_volume_m3=1e-4, specific_heat_ratio=1.4, initial_pressure_Pa=0)
    piston_area_m2 = positive_liquid_parameter(piston_area_m2, :piston_area_m2)
    initial_position_m = liquid_parameter(initial_position_m, :initial_position_m)
    if initial_position_m < 0
        throw(ArgumentError("initial_position_m must be nonnegative"))
    end
    orientation = liquid_choice(orientation, :orientation, (:positive, :negative))
    orientation_sign = orientation === :positive ? 1.0 : -1.0
    dead_volume_m3 = positive_liquid_parameter(dead_volume_m3, :dead_volume_m3)
    specific_heat_ratio = specific_heat_ratio_parameter(specific_heat_ratio, 2.0)
    initial_pressure_Pa = liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    return HydraulicPistonChamber(piston_area_m2, initial_position_m, orientation_sign, dead_volume_m3,
        specific_heat_ratio, initial_pressure_Pa, DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(component::HydraulicPistonChamber, port_parameters)
    return HydraulicPistonChamber(component.piston_area_m2, component.initial_position_m, component.orientation,
        component.dead_volume_m3, component.specific_heat_ratio, component.initial_pressure_Pa, port_parameters[1])
end

port_domains(::HydraulicPistonChamber) = (Hydraulic,)
component_states(::HydraulicPistonChamber) = 1
component_internals(::HydraulicPistonChamber) = 1
component_inputs(::HydraulicPistonChamber) = 1
has_state_dependent_coefficients(::HydraulicPistonChamber) = true
initial_states(component::HydraulicPistonChamber) = [component.initial_pressure_Pa]

@inline function evaluate!(residual, jacobian, ::HydraulicPistonChamber, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, component::HydraulicPistonChamber, view, point, mode)
    position_m = component.initial_position_m + component.orientation * input(point, view, 1)
    volume_m3 = max(component.dead_volume_m3 + component.piston_area_m2 * position_m, component.dead_volume_m3)
    pressure_Pa = state(point, view, 1)
    bulk_modulus_Pa = hydraulic_bulk_modulus(component.fluid, pressure_Pa, component.specific_heat_ratio)
    dx[view.states[1]] = internal(point, view, 1) * bulk_modulus_Pa / volume_m3
    return nothing
end
