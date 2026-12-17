# 2상 유체의 물성 센서 (포화 물성, 열역학 물성, 수송 물성, 건도)를 정의한다.

# 켠 값만 차례로 출력에 쓴다.
@inline function write_measured_outputs!(y, view, measures, values)
    output = 0
    for k in eachindex(measures)
        if measures[k]
            output += 1
            y[view.outputs[output]] = values[k]
        end
    end
    return nothing
end

"""
    SaturationPropertiesSensor2P(; temperature_measure=true, pressure_measure=false, energy_measure=:off,
        density_measure=:off)

포트 A의 포화 물성을 잰다. 유량은 0이다. 켠 묶음만 이 순서로 낸다.
- 온도: T_sat,l = T(ũ = 0, p), T_sat,v = T(ũ = 1, p) [K].
- 압력: T = T(ũ(u, p), p)일 때 p_sat,l = L(T_l(p_j), p_j; T), p_sat,v = L(T_v(p_j), p_j; T) [Pa].
  T_l, T_v는 온도 표의 포화 액체 행과 포화 증기 행이고 L은 1차원 선형 보간과 선형 외삽이다.
- 에너지 (`:internal_energy`, `:enthalpy`): u_sat,l(p), u_sat,v(p) [J/kg], 또는 h_sat = u_sat + p v_sat [J/kg].
- 밀도 (`:specific_volume`, `:density`): v_sat,l = v(0, p), v_sat,v = v(1, p) [m³/kg], 또는 ρ_sat = 1/v_sat [kg/m³].
표는 모두 선형 외삽이다. 검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct SaturationPropertiesSensor2P <: Component
    temperature_measure::Bool
    pressure_measure::Bool
    energy_measure::Symbol
    density_measure::Symbol
    fluid::TwoPhaseFluid
end

function SaturationPropertiesSensor2P(; temperature_measure=true, pressure_measure=false, energy_measure=:off,
        density_measure=:off)
    temperature_measure = liquid_flag(temperature_measure, :temperature_measure)
    pressure_measure = liquid_flag(pressure_measure, :pressure_measure)
    energy_measure = liquid_choice(energy_measure, :energy_measure, (:off, :internal_energy, :enthalpy))
    density_measure = liquid_choice(density_measure, :density_measure, (:off, :specific_volume, :density))
    if !temperature_measure && !pressure_measure && energy_measure === :off && density_measure === :off
        throw(ArgumentError("SaturationPropertiesSensor2P needs at least one measured quantity"))
    end
    return SaturationPropertiesSensor2P(temperature_measure, pressure_measure, energy_measure, density_measure,
        DEFAULT_TWO_PHASE_FLUID)
end

with_domain_parameters(component::SaturationPropertiesSensor2P, port_parameters) =
    SaturationPropertiesSensor2P(component.temperature_measure, component.pressure_measure, component.energy_measure,
        component.density_measure, port_parameters[1])

port_domains(::SaturationPropertiesSensor2P) = TWO_PHASE_PORT
port_node_suffixes(::SaturationPropertiesSensor2P) = TWO_PHASE_PORT_SUFFIXES
evaluate!(residual, jacobian, ::SaturationPropertiesSensor2P, view, point, mode) = nothing

# 켠 묶음 (온도, 압력, 에너지, 밀도) 하나마다 출력이 두 개다.
function saturation_sensor_groups(component::SaturationPropertiesSensor2P)
    return (component.temperature_measure, component.pressure_measure, component.energy_measure !== :off,
        component.density_measure !== :off)
end

component_outputs(component::SaturationPropertiesSensor2P) = 2 * count(saturation_sensor_groups(component))

"""
    two_phase_saturation_pressures(fluid, temperature_K) -> (p_sat,l, p_sat,v)

온도 T [K]의 포화 압력 [Pa]이다. 온도 표의 포화 액체 행 T_l(p_j)과 포화 증기 행 T_v(p_j)를
압력 격자 p_j에 대해 거꾸로 읽는다 (선형 보간과 선형 외삽).
"""
function two_phase_saturation_pressures(fluid::TwoPhaseFluid, temperature_K)
    liquid_row = length(fluid.unorm_liquid)
    liquid_temperatures = view(fluid.temperature_K, liquid_row, :)
    vapor_temperatures = view(fluid.temperature_K, liquid_row + 1, :)
    liquid_pressure = moist_air_linear_lookup(liquid_temperatures, fluid.pressures_Pa, temperature_K)
    vapor_pressure = moist_air_linear_lookup(vapor_temperatures, fluid.pressures_Pa, temperature_K)
    return liquid_pressure, vapor_pressure
end

@inline function component_outputs!(y, component::SaturationPropertiesSensor2P, view, point, mode)
    fluid = component.fluid
    pressure_Pa = across(point, view, 1)
    energy_J_kg = across(point, view, 2)
    output = 0
    if component.temperature_measure
        y[view.outputs[output + 1]] = two_phase_temperature(fluid, 0.0, pressure_Pa)
        y[view.outputs[output + 2]] = two_phase_temperature(fluid, 1.0, pressure_Pa)
        output += 2
    end
    if component.pressure_measure
        unorm, _, _ = two_phase_normalized_energy(fluid, energy_J_kg, pressure_Pa)
        temperature_K = two_phase_temperature(fluid, unorm, pressure_Pa)
        liquid_pressure, vapor_pressure = two_phase_saturation_pressures(fluid, temperature_K)
        y[view.outputs[output + 1]] = liquid_pressure
        y[view.outputs[output + 2]] = vapor_pressure
        output += 2
    end
    liquid_volume = two_phase_specific_volume(fluid, 0.0, pressure_Pa)
    vapor_volume = two_phase_specific_volume(fluid, 1.0, pressure_Pa)
    if component.energy_measure !== :off
        liquid_energy, vapor_energy = two_phase_saturation_energies(fluid, pressure_Pa)
        if component.energy_measure === :enthalpy
            # h_sat = u_sat + p v_sat
            liquid_energy += pressure_Pa * liquid_volume
            vapor_energy += pressure_Pa * vapor_volume
        end
        y[view.outputs[output + 1]] = liquid_energy
        y[view.outputs[output + 2]] = vapor_energy
        output += 2
    end
    if component.density_measure === :specific_volume
        y[view.outputs[output + 1]] = liquid_volume
        y[view.outputs[output + 2]] = vapor_volume
    elseif component.density_measure === :density
        y[view.outputs[output + 1]] = 1 / liquid_volume
        y[view.outputs[output + 2]] = 1 / vapor_volume
    end
    return nothing
end

"""
    ThermodynamicPropertiesSensor2P(; temperature=false, enthalpy=false, density=true, specific_volume=false,
        entropy=false)

포트 A의 열역학 물성을 잰다. 유량은 0이다. ũ = ũ(u, p)일 때 켠 출력만 이 순서로 낸다:
T = T(ũ, p) [K], h = u + p v [J/kg], ρ = 1/v [kg/m³], v = v(ũ, p) [m³/kg], s = s(ũ, p) [J/(kg·K)].
표는 모두 선형 외삽이다. 검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct ThermodynamicPropertiesSensor2P <: Component
    measures::NTuple{5, Bool}
    fluid::TwoPhaseFluid
end

function ThermodynamicPropertiesSensor2P(; temperature=false, enthalpy=false, density=true, specific_volume=false,
        entropy=false)
    measures = (liquid_flag(temperature, :temperature), liquid_flag(enthalpy, :enthalpy),
        liquid_flag(density, :density), liquid_flag(specific_volume, :specific_volume), liquid_flag(entropy, :entropy))
    if !any(measures)
        throw(ArgumentError("ThermodynamicPropertiesSensor2P needs at least one measured quantity"))
    end
    return ThermodynamicPropertiesSensor2P(measures, DEFAULT_TWO_PHASE_FLUID)
end

with_domain_parameters(component::ThermodynamicPropertiesSensor2P, port_parameters) =
    ThermodynamicPropertiesSensor2P(component.measures, port_parameters[1])

port_domains(::ThermodynamicPropertiesSensor2P) = TWO_PHASE_PORT
port_node_suffixes(::ThermodynamicPropertiesSensor2P) = TWO_PHASE_PORT_SUFFIXES
component_outputs(component::ThermodynamicPropertiesSensor2P) = count(component.measures)
evaluate!(residual, jacobian, ::ThermodynamicPropertiesSensor2P, view, point, mode) = nothing

@inline function component_outputs!(y, component::ThermodynamicPropertiesSensor2P, view, point, mode)
    fluid = component.fluid
    pressure_Pa = across(point, view, 1)
    energy_J_kg = across(point, view, 2)
    unorm, _, _ = two_phase_normalized_energy(fluid, energy_J_kg, pressure_Pa)
    temperature_K = two_phase_temperature(fluid, unorm, pressure_Pa)
    specific_volume = two_phase_specific_volume(fluid, unorm, pressure_Pa)
    # h = u + p v
    enthalpy_J_kg = energy_J_kg + pressure_Pa * specific_volume
    entropy_J_kgK = two_phase_bilinear(fluid.unorm, fluid.pressures_Pa, fluid.entropy_J_kgK, unorm, pressure_Pa)
    values = (temperature_K, enthalpy_J_kg, 1 / specific_volume, specific_volume, entropy_J_kgK)
    return write_measured_outputs!(y, view, component.measures, values)
end

"""
    TransportPropertiesSensor2P(; dynamic_viscosity_measure=true, kinematic_viscosity_measure=false,
        thermal_conductivity_measure=false, prandtl_number_measure=false)

포트 A의 수송 물성을 잰다. 유량은 0이다. ũ = ũ(u, p)일 때 켠 출력만 이 순서로 낸다:
μ = ν(ũ, p)/v(ũ, p) [Pa·s], ν(ũ, p) [m²/s], k(ũ, p) [W/(m·K)], Pr(ũ, p) [-].
ν, k, Pr은 끝값 외삽, v는 선형 외삽이다. 검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct TransportPropertiesSensor2P <: Component
    measures::NTuple{4, Bool}
    fluid::TwoPhaseFluid
end

function TransportPropertiesSensor2P(; dynamic_viscosity_measure=true, kinematic_viscosity_measure=false,
        thermal_conductivity_measure=false, prandtl_number_measure=false)
    measures = (liquid_flag(dynamic_viscosity_measure, :dynamic_viscosity_measure),
        liquid_flag(kinematic_viscosity_measure, :kinematic_viscosity_measure),
        liquid_flag(thermal_conductivity_measure, :thermal_conductivity_measure),
        liquid_flag(prandtl_number_measure, :prandtl_number_measure))
    if !any(measures)
        throw(ArgumentError("TransportPropertiesSensor2P needs at least one measured quantity"))
    end
    return TransportPropertiesSensor2P(measures, DEFAULT_TWO_PHASE_FLUID)
end

with_domain_parameters(component::TransportPropertiesSensor2P, port_parameters) =
    TransportPropertiesSensor2P(component.measures, port_parameters[1])

port_domains(::TransportPropertiesSensor2P) = TWO_PHASE_PORT
port_node_suffixes(::TransportPropertiesSensor2P) = TWO_PHASE_PORT_SUFFIXES
component_outputs(component::TransportPropertiesSensor2P) = count(component.measures)
evaluate!(residual, jacobian, ::TransportPropertiesSensor2P, view, point, mode) = nothing

@inline function component_outputs!(y, component::TransportPropertiesSensor2P, view, point, mode)
    fluid = component.fluid
    pressure_Pa = across(point, view, 1)
    energy_J_kg = across(point, view, 2)
    unorm, _, _ = two_phase_normalized_energy(fluid, energy_J_kg, pressure_Pa)
    grid = fluid.unorm
    pressures = fluid.pressures_Pa
    kinematic_viscosity = two_phase_bilinear_nearest(grid, pressures, fluid.kinematic_viscosity_m2_s, unorm, pressure_Pa)
    conductivity = two_phase_bilinear_nearest(grid, pressures, fluid.conductivity_W_mK, unorm, pressure_Pa)
    prandtl = two_phase_bilinear_nearest(grid, pressures, fluid.prandtl, unorm, pressure_Pa)
    specific_volume = two_phase_specific_volume(fluid, unorm, pressure_Pa)
    # μ = ν/v = ν ρ
    dynamic_viscosity = kinematic_viscosity / specific_volume
    values = (dynamic_viscosity, kinematic_viscosity, conductivity, prandtl)
    return write_measured_outputs!(y, view, component.measures, values)
end

"""
    VaporQualitySensor2P(; vapor_fraction_spec=:quality)

포트 A의 증기 분율 X 하나를 잰다. 유량은 0이다. p ≥ p_crit이면 X = −1이다. p < p_crit일 때
- `:quality`: X = clamp(ũ, 0, 1),
- `:void_fraction`: ũ ≤ 0이면 0, ũ ≥ 1이면 1, 그 사이에서 X = v_v ũ/(v_l + (v_v − v_l) ũ)다
  (v_l = v(0, p), v_v = v(1, p), 선형 외삽).
"""
struct VaporQualitySensor2P <: Component
    void_fraction::Bool
    fluid::TwoPhaseFluid
end

function VaporQualitySensor2P(; vapor_fraction_spec=:quality)
    vapor_fraction_spec = liquid_choice(vapor_fraction_spec, :vapor_fraction_spec, (:quality, :void_fraction))
    return VaporQualitySensor2P(vapor_fraction_spec === :void_fraction, DEFAULT_TWO_PHASE_FLUID)
end

with_domain_parameters(component::VaporQualitySensor2P, port_parameters) =
    VaporQualitySensor2P(component.void_fraction, port_parameters[1])

port_domains(::VaporQualitySensor2P) = TWO_PHASE_PORT
port_node_suffixes(::VaporQualitySensor2P) = TWO_PHASE_PORT_SUFFIXES
component_outputs(::VaporQualitySensor2P) = 1
evaluate!(residual, jacobian, ::VaporQualitySensor2P, view, point, mode) = nothing

"""
    two_phase_void_fraction(fluid, unorm, p)

기공률이다. ũ ≤ 0이면 0, ũ ≥ 1이면 1, 그 사이에서 α = v_v ũ/(v_l + (v_v − v_l) ũ)다
(v_l = v(0, p), v_v = v(1, p)).
"""
function two_phase_void_fraction(fluid::TwoPhaseFluid, unorm, p)
    if unorm <= 0
        return zero(unorm)
    end
    if unorm >= 1
        return one(unorm)
    end
    liquid_volume = two_phase_specific_volume(fluid, 0.0, p)
    vapor_volume = two_phase_specific_volume(fluid, 1.0, p)
    return vapor_volume * unorm / (liquid_volume + (vapor_volume - liquid_volume) * unorm)
end

@inline function component_outputs!(y, component::VaporQualitySensor2P, view, point, mode)
    fluid = component.fluid
    pressure_Pa = across(point, view, 1)
    energy_J_kg = across(point, view, 2)
    if pressure_Pa >= fluid.critical_pressure_Pa
        y[view.outputs[1]] = -1.0
        return nothing
    end
    unorm, _, _ = two_phase_normalized_energy(fluid, energy_J_kg, pressure_Pa)
    if component.void_fraction
        y[view.outputs[1]] = two_phase_void_fraction(fluid, unorm, pressure_Pa)
    else
        y[view.outputs[1]] = two_phase_vapor_quality(unorm)
    end
    return nothing
end
