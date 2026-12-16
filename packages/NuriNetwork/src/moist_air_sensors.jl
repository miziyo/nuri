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

# 습도 센서의 습도 지정 (ssc `HumiditySpec`).
const MOIST_AIR_HUMIDITY_SPECS = (:relative_humidity, :specific_humidity, :mole_fraction, :humidity_ratio,
    :wet_bulb_temperature)

"""
    MoistureTraceGasSensorMA(; humidity=true, humidity_spec=:relative_humidity, saturation_humidity=1,
        trace_gas=false, trace_gas_spec=:mass_fraction, water_droplets=false)

포트 A 하나, 유량 0이다. 절점 값 p, T, x_w를 쓴다. R = (1 − x̂) R_a + x̂ R_w, y_w = x_w R_w/R이다.
켠 출력만 이 순서로 낸다: 습도, 미량 기체, 물방울.
- 상대 습도: (p/p_ws(T)) y_w. 비습도: x_w. 몰분율: y_w. 습도비: (1 − x_ag)/x_ag (`dry_air_mass_fraction`).
- 습구 온도 T_w [K]: 내부 미지수이고 식은
  x_w = (y_ws h_vap(T_w) R_a − (1 − y_ws) R_w Δh_a)/((R_w + y_ws (R_a − R_w)) h_vap(T_w) − (1 − y_ws) R_w (Δh_a − Δh_w))다.
  y_ws = RH_ws p_ws(T_lim)/p, T_lim = clamp(T_w, T_min, T_max), Δh_a = h_a(T) − h_a(T_w), Δh_w = h_w(T) − h_w(T_w)다.
- 미량 기체 (질량·몰분율)와 물방울 출력은 0이다 (미량 기체와 물방울이 없음, 옵션 목록 ⑯).
검사: 출력이 하나 이상 켜져 있어야 한다. RH_ws > 0.
"""
struct MoistureTraceGasSensorMA <: Component
    humidity::Bool
    humidity_spec::Symbol
    saturation_humidity::Float64
    trace_gas::Bool
    water_droplets::Bool
    air::MoistAirProperties
end

function MoistureTraceGasSensorMA(; humidity=true, humidity_spec=:relative_humidity, saturation_humidity=1,
        trace_gas=false, trace_gas_spec=:mass_fraction, water_droplets=false)
    humidity = liquid_flag(humidity, :humidity)
    humidity_spec = liquid_choice(humidity_spec, :humidity_spec, MOIST_AIR_HUMIDITY_SPECS)
    saturation_humidity = positive_liquid_parameter(saturation_humidity, :saturation_humidity)
    trace_gas = liquid_flag(trace_gas, :trace_gas)
    liquid_choice(trace_gas_spec, :trace_gas_spec, (:mass_fraction, :mole_fraction))
    water_droplets = liquid_flag(water_droplets, :water_droplets)
    if !humidity && !trace_gas && !water_droplets
        throw(ArgumentError("MoistureTraceGasSensorMA needs at least one measurement"))
    end
    return MoistureTraceGasSensorMA(humidity, humidity_spec, saturation_humidity, trace_gas, water_droplets,
        DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::MoistureTraceGasSensorMA, port_parameters)
    return MoistureTraceGasSensorMA(component.humidity, component.humidity_spec, component.saturation_humidity,
        component.trace_gas, component.water_droplets, port_parameters[1])
end

# 습구 온도를 내부 미지수로 푸는가.
measures_wet_bulb(component::MoistureTraceGasSensorMA) =
    component.humidity && component.humidity_spec === :wet_bulb_temperature

port_domains(::MoistureTraceGasSensorMA) = MOIST_AIR_PORT
port_node_suffixes(::MoistureTraceGasSensorMA) = MOIST_AIR_PORT_SUFFIXES
component_internals(component::MoistureTraceGasSensorMA) = Int(measures_wet_bulb(component))
component_outputs(component::MoistureTraceGasSensorMA) =
    Int(component.humidity) + Int(component.trace_gas) + Int(component.water_droplets)
is_linear(component::MoistureTraceGasSensorMA) = !measures_wet_bulb(component)
initial_internals(component::MoistureTraceGasSensorMA) =
    measures_wet_bulb(component) ? [component.air.atmospheric_temperature_K] : Float64[]

function limit_newton_step!(component::MoistureTraceGasSensorMA, view, p, step)
    if measures_wet_bulb(component)
        clip_newton_step!(step, view.internals[1], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

"""
    wet_bulb_specific_humidity(air, p, T, T_w, saturation_humidity)

습구 온도 센서 식의 오른쪽: 온도 T, 습구 온도 T_w에서 단열 포화가 주는 비습도다 (p [Pa], T, T_w [K]).
"""
function wet_bulb_specific_humidity(air::MoistAirProperties, p, T, T_w, saturation_humidity)
    R_a = air.dry_air_gas_constant_J_kgK
    R_w = air.vapor_gas_constant_J_kgK
    # p_ws만 자른 습구 온도로 조회한다.
    limited_wet_bulb = clamp(T_w, air.minimum_temperature_K, air.maximum_temperature_K)
    saturation_mole_fraction = saturation_humidity / saturation_pressure_ratio(air, p, limited_wet_bulb)
    latent = moist_air_linear_lookup(air.temperatures_K, air.phase_change_enthalpy_J_kg, T_w)
    air_rise = dry_air_enthalpy(air, T) - dry_air_enthalpy(air, T_w)
    vapor_rise = water_vapor_enthalpy(air, T) - water_vapor_enthalpy(air, T_w)
    numerator = saturation_mole_fraction * R_a * latent - (1 - saturation_mole_fraction) * R_w * air_rise
    denominator = (R_w + saturation_mole_fraction * (R_a - R_w)) * latent -
        (1 - saturation_mole_fraction) * R_w * (air_rise - vapor_rise)
    return numerator / denominator
end

@inline function evaluate!(residual, jacobian, component::MoistureTraceGasSensorMA, view, point, mode)
    if !measures_wet_bulb(component)
        return nothing
    end
    # 내부 행: x_w − (습구 온도 식) = 0. 변수는 (p, T, x_w, T_w)다.
    columns = gas_local_columns(view, Val(3), Val(1))
    variables = seed_duals(gas_local_values(point, view, Val(3), Val(1)))
    equation = variables[3] - wet_bulb_specific_humidity(component.air, variables[1], variables[2], variables[4],
        component.saturation_humidity)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, (equation,))
    return nothing
end

"""
    moist_air_humidity_measure(air, p, T, x_w, spec)

습도 센서 출력 (습구 온도 제외): 상대 습도, 비습도, 몰분율, 습도비다.
"""
function moist_air_humidity_measure(air::MoistAirProperties, p, T, x_w, spec::Symbol)
    mole_fraction = x_w * air.vapor_gas_constant_J_kgK / moist_air_gas_constant(air, x_w)
    if spec === :relative_humidity
        return saturation_pressure_ratio(air, p, T) * mole_fraction
    end
    if spec === :specific_humidity
        return x_w
    end
    if spec === :mole_fraction
        return mole_fraction
    end
    dry_fraction = dry_air_mass_fraction(x_w)
    return (1 - dry_fraction) / dry_fraction
end

@inline function component_outputs!(y, component::MoistureTraceGasSensorMA, view, point, mode)
    output = 0
    if component.humidity
        output += 1
        if measures_wet_bulb(component)
            y[view.outputs[output]] = internal(point, view, 1)
        else
            y[view.outputs[output]] = moist_air_humidity_measure(component.air, across(point, view, 1),
                across(point, view, 2), across(point, view, 3), component.humidity_spec)
        end
    end
    if component.trace_gas
        output += 1
        y[view.outputs[output]] = 0.0
    end
    if component.water_droplets
        output += 1
        y[view.outputs[output]] = 0.0
    end
    return nothing
end

"""
    ThermodynamicPropertiesSensorMA(; enthalpy=false, density=true, specific_heat=false, entropy=false,
        enthalpy_reference=:property_tables, measurement_basis=:mixture)

포트 A 하나, 유량 0이다. 절점 값 p, T, x_w를 쓴다. 켠 출력만 이 순서로 낸다:
- h = (1 − x̂)(h_a(T) + Δ_a) + x̂ (h_w(T) + Δ_w) [J/kg]. `enthalpy_reference`가 `:property_tables`이면
  Δ_a = h_a,ref, Δ_w = h_w,ref (원래 표의 값), `:reference_temperature_vapor`이면 0, 0,
  `:reference_temperature_liquid`이면 Δ_a = 0, Δ_w = h_vap,ref다 (기준 온도 0 °C).
- ρ = p/(R T) [kg/m³].
- c_p = (1 − x̂) c_p,a(T) + x̂ c_p,w(T) [J/(kg·K)] (끝값 외삽).
- s = ∫dh/T(T) − ∫dh/T(T_atm) − R ln(p/p_atm) + s_mix [J/(kg·K)], ∫dh/T = (1 − x̂) ∫dh_a/T + x̂ ∫dh_w/T,
  s_mix = −((1 − x_w) R_a ln y_a + x_w R_w ln y_w), y_a = 1 − y_w (몰분율이 0 이하이면 그 로그는 0).
`measurement_basis = :dry_air`이면 h/x_ag, ρ x_ag, c_p/x_ag, s/x_ag를 낸다 (`dry_air_mass_fraction`).
검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct ThermodynamicPropertiesSensorMA <: Component
    measures::NTuple{4, Bool}
    enthalpy_reference::Symbol
    dry_air_basis::Bool
    air::MoistAirProperties
end

function ThermodynamicPropertiesSensorMA(; enthalpy=false, density=true, specific_heat=false, entropy=false,
        enthalpy_reference=:property_tables, measurement_basis=:mixture)
    measures = (liquid_flag(enthalpy, :enthalpy), liquid_flag(density, :density),
        liquid_flag(specific_heat, :specific_heat), liquid_flag(entropy, :entropy))
    if !any(measures)
        throw(ArgumentError("ThermodynamicPropertiesSensorMA needs at least one measured property"))
    end
    enthalpy_reference = liquid_choice(enthalpy_reference, :enthalpy_reference,
        (:property_tables, :reference_temperature_vapor, :reference_temperature_liquid))
    measurement_basis = liquid_choice(measurement_basis, :measurement_basis, (:mixture, :dry_air))
    return ThermodynamicPropertiesSensorMA(measures, enthalpy_reference, measurement_basis === :dry_air,
        DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::ThermodynamicPropertiesSensorMA, port_parameters)
    return ThermodynamicPropertiesSensorMA(component.measures, component.enthalpy_reference,
        component.dry_air_basis, port_parameters[1])
end

port_domains(::ThermodynamicPropertiesSensorMA) = MOIST_AIR_PORT
port_node_suffixes(::ThermodynamicPropertiesSensorMA) = MOIST_AIR_PORT_SUFFIXES
component_outputs(component::ThermodynamicPropertiesSensorMA) = count(component.measures)
evaluate!(residual, jacobian, ::ThermodynamicPropertiesSensorMA, view, point, mode) = nothing

"""
    moist_air_entropy_integral(air, T, x_w)

∫dh/T = (1 − x̂) ∫dh_a/T + x̂ ∫dh_w/T [J/(kg·K)] (선형 보간과 선형 외삽)다.
"""
function moist_air_entropy_integral(air::MoistAirProperties, T, x_w)
    air_integral = moist_air_linear_lookup(air.temperatures_K, air.air_entropy_integral_J_kgK, T)
    vapor_integral = moist_air_linear_lookup(air.temperatures_K, air.vapor_entropy_integral_J_kgK, T)
    return moist_air_mixture(air_integral, vapor_integral, x_w)
end

"""
    moist_air_entropy(air, p, T, x_w)

비엔트로피 s = ∫dh/T(T) − ∫dh/T(T_atm) − R ln(p/p_atm) + s_mix [J/(kg·K)]다 (대기 상태 기준).
"""
function moist_air_entropy(air::MoistAirProperties, p, T, x_w)
    R_a = air.dry_air_gas_constant_J_kgK
    R_w = air.vapor_gas_constant_J_kgK
    gas_constant = moist_air_gas_constant(air, x_w)
    vapor_mole_fraction = x_w * R_w / gas_constant
    air_mole_fraction = 1 - vapor_mole_fraction
    # 몰분율이 0 이하이면 그 로그 항은 0이다.
    log_air = air_mole_fraction > 0 ? log(air_mole_fraction) : zero(air_mole_fraction)
    log_vapor = vapor_mole_fraction > 0 ? log(vapor_mole_fraction) : zero(vapor_mole_fraction)
    mixing_entropy = -((1 - x_w) * R_a * log_air + x_w * R_w * log_vapor)
    integral = moist_air_entropy_integral(air, T, x_w)
    atmospheric_integral = moist_air_entropy_integral(air, air.atmospheric_temperature_K, x_w)
    return integral - atmospheric_integral - gas_constant * log(p / air.atmospheric_pressure_Pa) + mixing_entropy
end

@inline function component_outputs!(y, component::ThermodynamicPropertiesSensorMA, view, point, mode)
    air = component.air
    pressure_Pa = across(point, view, 1)
    temperature_K = across(point, view, 2)
    humidity = across(point, view, 3)
    # 엔탈피 기준 상태의 더하는 값.
    if component.enthalpy_reference === :property_tables
        air_offset = air.air_reference_enthalpy_J_kg
        vapor_offset = air.vapor_reference_enthalpy_J_kg
    elseif component.enthalpy_reference === :reference_temperature_vapor
        air_offset = 0.0
        vapor_offset = 0.0
    else
        air_offset = 0.0
        vapor_offset = air.phase_change_reference_enthalpy_J_kg
    end
    enthalpy = moist_air_mixture(dry_air_enthalpy(air, temperature_K) + air_offset,
        water_vapor_enthalpy(air, temperature_K) + vapor_offset, humidity)
    density = pressure_Pa / (moist_air_gas_constant(air, humidity) * temperature_K)
    specific_heat = moist_air_specific_heat(air, temperature_K, humidity)
    entropy = moist_air_entropy(air, pressure_Pa, temperature_K, humidity)
    if component.dry_air_basis
        dry_fraction = dry_air_mass_fraction(humidity)
        values = (enthalpy / dry_fraction, density * dry_fraction, specific_heat / dry_fraction,
            entropy / dry_fraction)
    else
        values = (enthalpy, density, specific_heat, entropy)
    end
    output = 0
    for k in 1:4
        if component.measures[k]
            output += 1
            y[view.outputs[output]] = values[k]
        end
    end
    return nothing
end

"""
    TransportPropertiesSensorMA(; dynamic_viscosity=true, kinematic_viscosity=false, thermal_conductivity=false,
        prandtl_number=false)

포트 A 하나, 유량 0이다. 절점 값 p, T, x_w를 쓴다. 수송 물성은 수증기 몰분율 y_w = x_w R_w/R로 섞는다
(끝값 외삽): μ = (1 − y_w) μ_a(T) + y_w μ_w(T) [Pa·s], k와 Pr도 같다. ν = μ R T/p [m²/s].
켠 출력만 μ, ν, k [W/(m·K)], Pr 순서로 낸다. 검사: 출력이 하나 이상 켜져 있어야 한다.
"""
struct TransportPropertiesSensorMA <: Component
    measures::NTuple{4, Bool}
    air::MoistAirProperties
end

function TransportPropertiesSensorMA(; dynamic_viscosity=true, kinematic_viscosity=false,
        thermal_conductivity=false, prandtl_number=false)
    measures = (liquid_flag(dynamic_viscosity, :dynamic_viscosity),
        liquid_flag(kinematic_viscosity, :kinematic_viscosity),
        liquid_flag(thermal_conductivity, :thermal_conductivity), liquid_flag(prandtl_number, :prandtl_number))
    if !any(measures)
        throw(ArgumentError("TransportPropertiesSensorMA needs at least one measured property"))
    end
    return TransportPropertiesSensorMA(measures, DEFAULT_MOIST_AIR)
end

with_domain_parameters(component::TransportPropertiesSensorMA, port_parameters) =
    TransportPropertiesSensorMA(component.measures, port_parameters[1])

port_domains(::TransportPropertiesSensorMA) = MOIST_AIR_PORT
port_node_suffixes(::TransportPropertiesSensorMA) = MOIST_AIR_PORT_SUFFIXES
component_outputs(component::TransportPropertiesSensorMA) = count(component.measures)
evaluate!(residual, jacobian, ::TransportPropertiesSensorMA, view, point, mode) = nothing

"""
    moist_air_transport_mixture(air, air_table, vapor_table, T, x_w)

수송 물성의 몰분율 혼합 (1 − y_w) C_a(T) + y_w C_w(T)이다 (끝값 외삽, y_w = x_w R_w/R).
"""
function moist_air_transport_mixture(air::MoistAirProperties, air_table, vapor_table, T, x_w)
    mole_fraction = x_w * air.vapor_gas_constant_J_kgK / moist_air_gas_constant(air, x_w)
    air_value = moist_air_nearest_lookup(air.temperatures_K, air_table, T)
    vapor_value = moist_air_nearest_lookup(air.temperatures_K, vapor_table, T)
    return (1 - mole_fraction) * air_value + mole_fraction * vapor_value
end

@inline function component_outputs!(y, component::TransportPropertiesSensorMA, view, point, mode)
    air = component.air
    pressure_Pa = across(point, view, 1)
    temperature_K = across(point, view, 2)
    humidity = across(point, view, 3)
    viscosity = moist_air_transport_mixture(air, air.air_viscosity_Pa_s, air.vapor_viscosity_Pa_s,
        temperature_K, humidity)
    density = pressure_Pa / (moist_air_gas_constant(air, humidity) * temperature_K)
    conductivity = moist_air_transport_mixture(air, air.air_conductivity_W_mK, air.vapor_conductivity_W_mK,
        temperature_K, humidity)
    prandtl = moist_air_transport_mixture(air, air.air_prandtl, air.vapor_prandtl, temperature_K, humidity)
    values = (viscosity, viscosity / density, conductivity, prandtl)
    output = 0
    for k in 1:4
        if component.measures[k]
            output += 1
            y[view.outputs[output]] = values[k]
        end
    end
    return nothing
end
