# 2상 유체의 유량 센서와 압력·온도·내부 에너지 센서를 정의한다.

"""
    FlowRateSensor2P(; mass_flow=true, volumetric_flow=false, energy_flow=true)

p_A = p_B, u_A = u_B를 유지하며 A에서 B로 흐르는 질량 유량 ṁ과 에너지 유량 Φ (내부 미지수)를 잰다.
켠 출력만 이 순서로 낸다: ṁ [kg/s], ṁ v [m³/s] (v = v(ũ(u_A, p_A), p_A), 선형 외삽), Φ [W].
검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct FlowRateSensor2P <: Component
    measures::NTuple{3, Bool}
    fluid::TwoPhaseFluid
end

function FlowRateSensor2P(; mass_flow=true, volumetric_flow=false, energy_flow=true)
    measures = (liquid_flag(mass_flow, :mass_flow), liquid_flag(volumetric_flow, :volumetric_flow),
        liquid_flag(energy_flow, :energy_flow))
    if !any(measures)
        throw(ArgumentError("FlowRateSensor2P needs at least one measured flow"))
    end
    return FlowRateSensor2P(measures, DEFAULT_TWO_PHASE_FLUID)
end

with_domain_parameters(component::FlowRateSensor2P, port_parameters) =
    FlowRateSensor2P(component.measures, port_parameters[1])

port_domains(::FlowRateSensor2P) = TWO_PHASE_TWO_PORTS
port_node_suffixes(::FlowRateSensor2P) = TWO_PHASE_TWO_PORT_SUFFIXES
component_internals(::FlowRateSensor2P) = 2
component_outputs(component::FlowRateSensor2P) = count(component.measures)

# 유량 센서의 식은 기체 센서와 같은 꼴이다: p_A = p_B, u_A = u_B, 내부 미지수 ṁ, Φ가 지나간다.
evaluate!(residual, jacobian, ::FlowRateSensor2P, view, point, mode) =
    evaluate_gas_through_sensor!(residual, jacobian, view, point)

@inline function component_outputs!(y, component::FlowRateSensor2P, view, point, mode)
    fluid = component.fluid
    mass_flow_kg_s = internal(point, view, 1)
    pressure_Pa = across(point, view, 1)
    unorm, _, _ = two_phase_normalized_energy(fluid, across(point, view, 2), pressure_Pa)
    specific_volume = two_phase_specific_volume(fluid, unorm, pressure_Pa)
    values = (mass_flow_kg_s, mass_flow_kg_s * specific_volume, internal(point, view, 2))
    output = 0
    for k in 1:3
        if component.measures[k]
            output += 1
            y[view.outputs[output]] = values[k]
        end
    end
    return nothing
end

"""
    PressureInternalEnergySensor2P(; reference=:absolute, pressure=true, pressure_spec=:absolute,
        temperature=false, internal_energy=false)

유량은 0이다. `reference = :difference`이면 포트 A, B로 p_A − p_B, T_A − T_B, u_A − u_B를 잰다.
`:absolute`이면 포트 A 하나로 p_A (`pressure_spec = :absolute`) 또는 p_A − p_atm (`:gauge`), T_A, u_A를 잰다.
T = T(ũ(u, p), p)다 (선형 외삽). 켠 출력만 (압력 [Pa], 온도 [K], 내부 에너지 [J/kg]) 순서로 낸다.
검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct PressureInternalEnergySensor2P <: Component
    difference::Bool
    gauge::Bool
    measures::NTuple{3, Bool}
    fluid::TwoPhaseFluid
end

function PressureInternalEnergySensor2P(; reference=:absolute, pressure=true, pressure_spec=:absolute,
        temperature=false, internal_energy=false)
    reference = liquid_choice(reference, :reference, (:absolute, :difference))
    pressure_spec = liquid_choice(pressure_spec, :pressure_spec, (:absolute, :gauge))
    measures = (liquid_flag(pressure, :pressure), liquid_flag(temperature, :temperature),
        liquid_flag(internal_energy, :internal_energy))
    if !any(measures)
        throw(ArgumentError("PressureInternalEnergySensor2P needs at least one measured quantity"))
    end
    return PressureInternalEnergySensor2P(reference === :difference, pressure_spec === :gauge, measures,
        DEFAULT_TWO_PHASE_FLUID)
end

with_domain_parameters(component::PressureInternalEnergySensor2P, port_parameters) =
    PressureInternalEnergySensor2P(component.difference, component.gauge, component.measures, port_parameters[1])

port_domains(component::PressureInternalEnergySensor2P) = component.difference ? TWO_PHASE_TWO_PORTS : TWO_PHASE_PORT
port_node_suffixes(component::PressureInternalEnergySensor2P) =
    component.difference ? TWO_PHASE_TWO_PORT_SUFFIXES : TWO_PHASE_PORT_SUFFIXES
component_outputs(component::PressureInternalEnergySensor2P) = count(component.measures)
evaluate!(residual, jacobian, ::PressureInternalEnergySensor2P, view, point, mode) = nothing

# 절점 (p, u)의 온도 [K]다.
function two_phase_node_temperature(fluid::TwoPhaseFluid, pressure_Pa, energy_J_kg)
    unorm, _, _ = two_phase_normalized_energy(fluid, energy_J_kg, pressure_Pa)
    return two_phase_temperature(fluid, unorm, pressure_Pa)
end

@inline function component_outputs!(y, component::PressureInternalEnergySensor2P, view, point, mode)
    fluid = component.fluid
    pressure_Pa = across(point, view, 1)
    energy_J_kg = across(point, view, 2)
    temperature_K = two_phase_node_temperature(fluid, pressure_Pa, energy_J_kg)
    if component.difference
        pressure_b = across(point, view, 3)
        energy_b = across(point, view, 4)
        temperature_K -= two_phase_node_temperature(fluid, pressure_b, energy_b)
        pressure_Pa -= pressure_b
        energy_J_kg -= energy_b
    elseif component.gauge
        pressure_Pa -= fluid.atmospheric_pressure_Pa
    end
    values = (pressure_Pa, temperature_K, energy_J_kg)
    output = 0
    for k in 1:3
        if component.measures[k]
            output += 1
            y[view.outputs[output]] = values[k]
        end
    end
    return nothing
end
