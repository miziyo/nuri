# 습공기 분야의 센서: 압력·온도 센서, 유량 센서 (명세 059e1).

"""
    PressureTemperatureSensorMA(; reference=:absolute, pressure=true, pressure_spec=:absolute, temperature=false)

유량은 0이다. `reference = :difference`이면 포트 A, B로 압력 p_A − p_B와 온도 T_A − T_B를 잰다.
`:absolute`이면 포트 A 하나로 압력 p_A (`pressure_spec = :absolute`) 또는 p_A − p_atm (`:gauge`)과
온도 T_A를 잰다. 켠 출력만 (압력 [Pa], 온도 [K]) 순서로 낸다. 검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct PressureTemperatureSensorMA <: Component
    difference::Bool
    gauge::Bool
    pressure::Bool
    temperature::Bool
    air::MoistAirProperties
end

function PressureTemperatureSensorMA(; reference=:absolute, pressure=true, pressure_spec=:absolute,
        temperature=false)
    reference = liquid_choice(reference, :reference, (:absolute, :difference))
    pressure = liquid_flag(pressure, :pressure)
    pressure_spec = liquid_choice(pressure_spec, :pressure_spec, (:absolute, :gauge))
    temperature = liquid_flag(temperature, :temperature)
    if !pressure && !temperature
        throw(ArgumentError("PressureTemperatureSensorMA needs pressure or temperature"))
    end
    return PressureTemperatureSensorMA(reference === :difference, pressure_spec === :gauge, pressure, temperature,
        DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::PressureTemperatureSensorMA, port_parameters)
    return PressureTemperatureSensorMA(component.difference, component.gauge, component.pressure,
        component.temperature, port_parameters[1])
end

port_domains(component::PressureTemperatureSensorMA) = component.difference ? MOIST_AIR_TWO_PORTS : MOIST_AIR_PORT
port_node_suffixes(component::PressureTemperatureSensorMA) =
    component.difference ? MOIST_AIR_TWO_PORT_SUFFIXES : MOIST_AIR_PORT_SUFFIXES
component_outputs(component::PressureTemperatureSensorMA) = Int(component.pressure) + Int(component.temperature)
evaluate!(residual, jacobian, ::PressureTemperatureSensorMA, view, point, mode) = nothing

@inline function component_outputs!(y, component::PressureTemperatureSensorMA, view, point, mode)
    pressure_Pa = across(point, view, 1)
    temperature_K = across(point, view, 2)
    if component.difference
        pressure_Pa -= across(point, view, 4)
        temperature_K -= across(point, view, 5)
    elseif component.gauge
        pressure_Pa -= component.air.atmospheric_pressure_Pa
    end
    output = 0
    if component.pressure
        output += 1
        y[view.outputs[output]] = pressure_Pa
    end
    if component.temperature
        output += 1
        y[view.outputs[output]] = temperature_K
    end
    return nothing
end

"""
    FlowRateSensorMA(; mass_flow=true, volumetric_flow=false, energy_flow=false, vapor_flow=false,
        volumetric_flow_conditions=:actual, standard_pressure_Pa=101325, standard_temperature_K=293.15,
        standard_relative_humidity=0.65)

p_A = p_B, T_A = T_B, x_w,A = x_w,B를 유지하며 A에서 B로 질량 유량 ṁ, 에너지 유량 Φ, 수증기 유량 ṁ_w
(내부 미지수)가 지나간다. 켠 출력만 이 순서로 낸다: ṁ [kg/s], 부피 유량 V̇ [m³/s], Φ [W], ṁ_w [kg/s].
- 실제 조건: V̇ = ṁ R(x_w,A) T_A/p_A,
- 표준 조건: V̇ = ṁ/ρ_std, y_w,std = RH_std p_ws(T_std)/p_std, R_std = R_a/(1 − (1 − R_a/R_w) y_w,std),
  ρ_std = p_std/(R_std T_std)다.
검사: 출력이 하나 이상 켜져 있어야 한다. 표준 압력과 온도 > 0, 0 ≤ RH_std ≤ p_std/p_ws(T_std).
"""
struct FlowRateSensorMA <: Component
    measures::NTuple{4, Bool}
    actual_conditions::Bool
    standard_pressure_Pa::Float64
    standard_temperature_K::Float64
    standard_relative_humidity::Float64
    air::MoistAirProperties
end

function FlowRateSensorMA(; mass_flow=true, volumetric_flow=false, energy_flow=false, vapor_flow=false,
        volumetric_flow_conditions=:actual, standard_pressure_Pa=101325, standard_temperature_K=293.15,
        standard_relative_humidity=0.65)
    measures = (liquid_flag(mass_flow, :mass_flow), liquid_flag(volumetric_flow, :volumetric_flow),
        liquid_flag(energy_flow, :energy_flow), liquid_flag(vapor_flow, :vapor_flow))
    if !any(measures)
        throw(ArgumentError("FlowRateSensorMA needs at least one measured flow"))
    end
    volumetric_flow_conditions = liquid_choice(volumetric_flow_conditions, :volumetric_flow_conditions,
        (:standard, :actual))
    standard_pressure_Pa = positive_liquid_parameter(standard_pressure_Pa, :standard_pressure_Pa)
    standard_temperature_K = positive_liquid_parameter(standard_temperature_K, :standard_temperature_K)
    standard_relative_humidity = liquid_parameter(standard_relative_humidity, :standard_relative_humidity)
    if standard_relative_humidity < 0
        throw(ArgumentError("standard_relative_humidity must not be negative"))
    end
    return FlowRateSensorMA(measures, volumetric_flow_conditions === :actual, standard_pressure_Pa,
        standard_temperature_K, standard_relative_humidity, DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::FlowRateSensorMA, port_parameters)
    air = port_parameters[1]
    ratio = saturation_pressure_ratio(air, component.standard_pressure_Pa, component.standard_temperature_K)
    if component.standard_relative_humidity > ratio
        throw(ArgumentError("standard_relative_humidity must not exceed p_std/p_ws(T_std)"))
    end
    return FlowRateSensorMA(component.measures, component.actual_conditions, component.standard_pressure_Pa,
        component.standard_temperature_K, component.standard_relative_humidity, air)
end

port_domains(::FlowRateSensorMA) = MOIST_AIR_TWO_PORTS
port_node_suffixes(::FlowRateSensorMA) = MOIST_AIR_TWO_PORT_SUFFIXES
component_internals(::FlowRateSensorMA) = 3
component_outputs(component::FlowRateSensorMA) = count(component.measures)

@inline function evaluate!(residual, jacobian, ::FlowRateSensorMA, view, point, mode)
    add_moist_air_two_port_flows!(residual, jacobian, view, point)
    # p_A − p_B = 0, T_A − T_B = 0, x_w,A − x_w,B = 0 (내부 미지수 행 1, 2, 3).
    columns = view.internals
    for k in 1:3
        residual[columns[k]] += across(point, view, k) - across(point, view, k + 3)
        add_jacobian!(jacobian, columns[k], port_node(view, k), 1.0)
        add_jacobian!(jacobian, columns[k], port_node(view, k + 3), -1.0)
    end
    return nothing
end

"""
    standard_moist_air_density(air, p_std, T_std, RH_std)

표준 조건의 습공기 밀도 ρ_std = p_std/(R_std T_std) [kg/m³]다. y_w,std = RH_std p_ws(T_std)/p_std,
R_std = R_a/(1 − (1 − R_a/R_w) y_w,std)다.
"""
function standard_moist_air_density(air::MoistAirProperties, p_std, T_std, RH_std)
    mole_fraction = RH_std / saturation_pressure_ratio(air, p_std, T_std)
    R_a = air.dry_air_gas_constant_J_kgK
    R_w = air.vapor_gas_constant_J_kgK
    gas_constant = R_a / (1 - (1 - R_a / R_w) * mole_fraction)
    return p_std / (gas_constant * T_std)
end

@inline function component_outputs!(y, component::FlowRateSensorMA, view, point, mode)
    air = component.air
    mass_flow_kg_s = internal(point, view, 1)
    if component.actual_conditions
        pressure_Pa = across(point, view, 1)
        temperature_K = across(point, view, 2)
        humidity = across(point, view, 3)
        density = pressure_Pa / (moist_air_gas_constant(air, humidity) * temperature_K)
    else
        density = standard_moist_air_density(air, component.standard_pressure_Pa, component.standard_temperature_K,
            component.standard_relative_humidity)
    end
    values = (mass_flow_kg_s, mass_flow_kg_s / density, internal(point, view, 2), internal(point, view, 3))
    output = 0
    for k in 1:4
        if component.measures[k]
            output += 1
            y[view.outputs[output]] = values[k]
        end
    end
    return nothing
end
