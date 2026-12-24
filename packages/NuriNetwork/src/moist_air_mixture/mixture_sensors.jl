# 혼합 습공기의 센서: 압력·온도, 유량, 습도·미량 기체, 열역학 물성, 수송 물성.

const MixtureSensor = Union{MixtureComponent{PressureTemperatureSensorMA}, MixtureComponent{MoistureTraceGasSensorMA},
    MixtureComponent{ThermodynamicPropertiesSensorMA}, MixtureComponent{TransportPropertiesSensorMA}}

port_domains(::MixtureSensor) = MIXTURE_PORT
port_node_suffixes(::MixtureSensor) = MIXTURE_PORT_SUFFIXES
component_outputs(component::MixtureSensor) = component_outputs(component.base)
evaluate!(residual, jacobian, ::MixtureSensor, view, point, mode) = nothing

# 켠 출력만 차례대로 쓴다.
@inline function write_measures!(y, view, measures, values)
    output = 0
    for k in eachindex(measures)
        if measures[k]
            output += 1
            y[view.outputs[output]] = values[k]
        end
    end
    return nothing
end

function port_domains(component::MixtureComponent{PressureTemperatureSensorMA})
    return component.base.difference ? (MIXTURE_PORT..., MIXTURE_PORT...) : MIXTURE_PORT
end

function port_node_suffixes(component::MixtureComponent{PressureTemperatureSensorMA})
    return component.base.difference ? (MIXTURE_PORT_SUFFIXES..., MIXTURE_PORT_SUFFIXES...) : MIXTURE_PORT_SUFFIXES
end

function component_outputs!(y, component::MixtureComponent{PressureTemperatureSensorMA}, view, point, mode)
    base = component.base
    pressure_Pa = across(point, view, 1)
    temperature_K = across(point, view, 2)
    if base.difference
        pressure_Pa -= across(point, view, 6)
        temperature_K -= across(point, view, 7)
    elseif base.gauge
        pressure_Pa -= component.air.atmospheric_pressure_Pa
    end
    write_measures!(y, view, (base.pressure, base.temperature), (pressure_Pa, temperature_K))
    return nothing
end

# 유량 센서. 켠 출력은 ṁ, V̇, Φ, ṁ_w, ṁ_g, ṁ_d 차례다. 켜는 값은 모두 `settings`에 둔다.
mixture_defaults(::Type{FlowRateSensorMA}) = (; mass_flow=true, volumetric_flow=false, energy_flow=false,
    vapor_flow=false, trace_gas_flow=false, droplet_flow=false)

function checked_mixture_settings(::Type{FlowRateSensorMA}, settings)
    measures = map(name -> liquid_flag(settings[name], name), keys(settings))
    if !any(measures)
        throw(ArgumentError("FlowRateSensorMA needs at least one measured flow"))
    end
    return (; measures)
end

component_internals(::MixtureComponent{FlowRateSensorMA}) = 5
component_outputs(component::MixtureComponent{FlowRateSensorMA}) = count(component.settings.measures)
is_linear(::MixtureComponent{FlowRateSensorMA}) = true

function evaluate!(residual, jacobian, ::MixtureComponent{FlowRateSensorMA}, view, point, mode)
    add_mixture_two_port_flows!(residual, jacobian, view, point)
    # 두 포트의 절점 값 다섯이 같다.
    for j in 1:5
        row = view.internals[j]
        residual[row] += across(point, view, j) - across(point, view, j + 5)
        add_jacobian!(jacobian, row, port_node(view, j), 1.0)
        add_jacobian!(jacobian, row, port_node(view, j + 5), -1.0)
    end
    return nothing
end

function component_outputs!(y, component::MixtureComponent{FlowRateSensorMA}, view, point, mode)
    base = component.base
    air = component.air
    if base.actual_conditions
        gas_constant = moist_air_gas_constant(air, node_fractions(point, view, 1))
        density = across(point, view, 1) / (gas_constant * across(point, view, 2))
    else
        density = standard_moist_air_density(air.moist_air, base.standard_pressure_Pa, base.standard_temperature_K,
            base.standard_relative_humidity)
    end
    mass_flow_kg_s = internal(point, view, 1)
    write_measures!(y, view, component.settings.measures, (mass_flow_kg_s, mass_flow_kg_s / density,
        internal(point, view, 2), internal(point, view, 3), internal(point, view, 4), internal(point, view, 5)))
    return nothing
end

# 습도·미량 기체 센서.
mixture_defaults(::Type{MoistureTraceGasSensorMA}) = (; trace_gas_spec=:mass_fraction)
checked_mixture_settings(::Type{MoistureTraceGasSensorMA}, settings) =
    (; trace_gas_spec=liquid_choice(settings.trace_gas_spec, :trace_gas_spec, TRACE_GAS_SPECS))

component_internals(component::MixtureComponent{MoistureTraceGasSensorMA}) = component_internals(component.base)
is_linear(component::MixtureComponent{MoistureTraceGasSensorMA}) = is_linear(component.base)
initial_internals(component::MixtureComponent{MoistureTraceGasSensorMA}) = initial_internals(component.base)
limit_newton_step!(component::MixtureComponent{MoistureTraceGasSensorMA}, view, p, step) =
    limit_newton_step!(component.base, view, p, step)

"""
    mixture_wet_bulb_humidity(air, p, T, T_w, x_g, saturation_humidity)

습구 온도 센서 식의 오른쪽이다. `wet_bulb_specific_humidity`에서 건공기를 건공기와 미량 기체의 섞음으로 바꾼다:
R_a → R_a + x_g (R_g − R_a), Δh_a → Δh_a + x_g (Δh_g − Δh_a) (분자만).
"""
function mixture_wet_bulb_humidity(air::MoistAirMixtureProperties, p, T, T_w, x_g, saturation_humidity)
    dry = air.moist_air
    R_a = air.dry_air_gas_constant_J_kgK
    R_w = air.vapor_gas_constant_J_kgK
    limited_wet_bulb = clamp(T_w, air.minimum_temperature_K, air.maximum_temperature_K)
    y = saturation_humidity / saturation_pressure_ratio(dry, p, limited_wet_bulb)
    latent = moist_air_linear_lookup(dry.temperatures_K, dry.phase_change_enthalpy_J_kg, T_w)
    air_rise = dry_air_enthalpy(dry, T) - dry_air_enthalpy(dry, T_w)
    vapor_rise = water_vapor_enthalpy(dry, T) - water_vapor_enthalpy(dry, T_w)
    trace_rise = trace_gas_enthalpy(air, T) - trace_gas_enthalpy(air, T_w)
    numerator = y * (R_a + x_g * (air.trace_gas_constant_J_kgK - R_a)) * latent -
        (1 - y) * R_w * (air_rise + x_g * (trace_rise - air_rise))
    return numerator / ((R_w + y * (R_a - R_w)) * latent - (1 - y) * R_w * (air_rise - vapor_rise))
end

function evaluate!(residual, jacobian, component::MixtureComponent{MoistureTraceGasSensorMA}, view, point, mode)
    if !measures_wet_bulb(component.base)
        return nothing
    end
    columns = gas_local_columns(view, Val(5), Val(1))
    z = seed_duals(gas_local_values(point, view, Val(5), Val(1)))
    equation = z[3] - mixture_wet_bulb_humidity(component.air, z[1], z[2], z[6], z[4],
        component.base.saturation_humidity)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, (equation,))
    return nothing
end

function component_outputs!(y, component::MixtureComponent{MoistureTraceGasSensorMA}, view, point, mode)
    base = component.base
    air = component.air
    x = node_fractions(point, view, 1)
    y_w, y_g = mixture_mole_fractions(air, x)
    if measures_wet_bulb(base)
        humidity = internal(point, view, 1)
    elseif base.humidity_spec === :relative_humidity
        humidity = saturation_pressure_ratio(air.moist_air, across(point, view, 1), across(point, view, 2)) * y_w
    elseif base.humidity_spec === :specific_humidity
        humidity = x[1]
    elseif base.humidity_spec === :mole_fraction
        humidity = y_w
    else
        humidity = moist_air_humidity_ratio(x)
    end
    trace_gas = component.settings.trace_gas_spec === :mass_fraction ? x[2] : y_g
    write_measures!(y, view, (base.humidity, base.trace_gas, base.water_droplets), (humidity, trace_gas, x[3]))
    return nothing
end

"""
    mixture_entropy(air, p, T, x)

비엔트로피 s = ∫dh/T(T) − ∫dh/T(T_atm) − R ln(p/p_atm) + s_mix [J/(kg·K)]다.
s_mix = −((1 − x_w − x_g) R_a ln y_a + x_w R_w ln y_w + x_g R_g ln y_g), 몰분율이 0 이하이면 그 로그는 0이다.
"""
function mixture_entropy(air::MoistAirMixtureProperties, p, T, x::MixtureFractions)
    positive_log(value) = value > 0 ? log(value) : zero(value)
    y_w, y_g = mixture_mole_fractions(air, x)
    mixing_entropy = -((1 - x[1] - x[2]) * air.dry_air_gas_constant_J_kgK * positive_log(1 - y_w - y_g) +
        x[1] * air.vapor_gas_constant_J_kgK * positive_log(y_w) +
        x[2] * air.trace_gas_constant_J_kgK * positive_log(y_g))
    return moist_air_entropy_integral(air, T, x) -
        moist_air_entropy_integral(air, air.atmospheric_temperature_K, x) -
        moist_air_gas_constant(air, x) * log(p / air.atmospheric_pressure_Pa) + mixing_entropy
end

function component_outputs!(y, component::MixtureComponent{ThermodynamicPropertiesSensorMA}, view, point, mode)
    base = component.base
    air = component.air
    pressure_Pa = across(point, view, 1)
    temperature_K = across(point, view, 2)
    x = node_fractions(point, view, 1)
    # 엔탈피 기준 상태의 더하는 값 (건공기, 수증기, 미량 기체). 물방울에는 수증기의 값을 더한다.
    offsets = (0.0, 0.0, 0.0)
    if base.enthalpy_reference === :property_tables
        offsets = (air.air_reference_enthalpy_J_kg, air.vapor_reference_enthalpy_J_kg,
            air.trace_gas_reference_enthalpy_J_kg)
    elseif base.enthalpy_reference === :reference_temperature_liquid
        offsets = (0.0, air.phase_change_reference_enthalpy_J_kg, 0.0)
    end
    enthalpy = moist_air_enthalpy(air, temperature_K, x) + mixture_average(offsets..., x[1], x[2]) + x[3] * offsets[2]
    density = pressure_Pa / (moist_air_gas_constant(air, x) * temperature_K)
    specific_heat = moist_air_specific_heat(air, temperature_K, x)
    entropy = mixture_entropy(air, pressure_Pa, temperature_K, x)
    dry_fraction = base.dry_air_basis ? dry_air_mass_fraction(x) : 1.0
    write_measures!(y, view, base.measures, (enthalpy / dry_fraction, density * dry_fraction,
        specific_heat / dry_fraction, entropy / dry_fraction))
    return nothing
end

function component_outputs!(y, component::MixtureComponent{TransportPropertiesSensorMA}, view, point, mode)
    air = component.air
    temperature_K = across(point, view, 2)
    x = node_fractions(point, view, 1)
    _, viscosity, conductivity, prandtl = moist_air_pipe_properties(air, temperature_K, x)
    density = across(point, view, 1) / (moist_air_gas_constant(air, x) * temperature_K)
    write_measures!(y, view, component.base.measures, (viscosity, viscosity / density, conductivity, prandtl))
    return nothing
end
