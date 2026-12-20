# 505a 기체·습공기·열액체·2상 유체 경계의 질량과 에너지 유량. 두 유체의 엔탈피 영점은 다를 수 있다.
struct EnergyInterface{A,B} <: Component
    left::A
    right::B
    area_m2::Float64
    humidity_input::Bool
    humidity_spec::Symbol
    humidity::Float64
    saturation_humidity::Float64
    phase_check::Symbol
    input_check::Symbol
end

"""
    Interface2PG(; area_m2=0.01, phase_check=:error)

포트 (2P, G)에서 압력 [Pa], 온도 [K]를 맞추고 증기 상태를 검사한다.
두 포트로 들어오는 에너지 유량은 Φ_2P + Φ_G = ṁ_2P (hₜ,₂ₚ − hₜ,ɢ) [W]이다.
"""
const Interface2PG = EnergyInterface{TwoPhaseFluid,GasProperties{PerfectGas}}

"""
    Interface2PTL(; area_m2=0.01, phase_check=:error)

포트 (2P, TL)에서 p_2P = p_TL, T_2P = T_TL이다. 2상 유체의 상태는 액체 범위여야 한다.
질량 유량의 합은 0이고 에너지 유량의 합은 ṁ_2P (hₜ,₂ₚ − hₜ,ₜₗ) [W]이다.
"""
const Interface2PTL = EnergyInterface{TwoPhaseFluid,ThermalLiquidFluid}

"""
    InterfaceGMA(; area_m2=0.01, humidity_spec=:relative_humidity, humidity=0.5, humidity_input=false, input_check=:warn, ...)

포트 (G, MA)에서 압력과 온도는 같다. 에너지 유량의 합은 ṁ_G (hₜ,ɢ − hₜ,ₘₐ) [W]이다.
습공기로 내보내는 수증기 유량은 지정 습도, 반대 방향은 습공기 절점의 비습도에 따른다.
"""
const InterfaceGMA = EnergyInterface{GasProperties{PerfectGas},MoistAirProperties}

"""
    Interface2PMA(; area_m2=0.01, humidity_spec=:relative_humidity, humidity=0.5, phase_check=:error, input_check=:warn, ...)

포트 (2P, MA)에서 압력과 온도는 같다. 에너지 유량의 합은 ṁ_2P (hₜ,₂ₚ − hₜ,ₘₐ) [W]이다.
2상 유체의 상태는 증기 범위여야 하며, 습공기 쪽에서는 유동의 방향에 따라 수증기를 수송한다.
"""
const Interface2PMA = EnergyInterface{TwoPhaseFluid,MoistAirProperties}

function fluid_energy_interface(left, right, area_m2, phase_check; humidity_input=false,
        humidity_spec=:relative_humidity, humidity=0.5, saturation_humidity=1.0, input_check=:warn)
    area = positive_area_parameter(area_m2, :area_m2)
    check = liquid_choice(phase_check, :phase_check, (:error, :warn, :none))
    controlled = liquid_flag(humidity_input, :humidity_input)
    spec = liquid_choice(humidity_spec, :humidity_spec, MOIST_AIR_HUMIDITY_SPECS)
    value = moist_air_humidity_value(humidity, spec)
    saturation = positive_liquid_parameter(saturation_humidity, :saturation_humidity)
    action = liquid_choice(input_check, :input_check, (:error, :warn, :limit))
    return EnergyInterface(left, right, area, controlled, spec, value, saturation, check, action)
end

function Interface2PG(; area_m2=0.01, phase_check=:error)
    return fluid_energy_interface(DEFAULT_TWO_PHASE_FLUID, DEFAULT_GAS, area_m2, phase_check)
end

function Interface2PTL(; area_m2=0.01, phase_check=:error)
    return fluid_energy_interface(DEFAULT_TWO_PHASE_FLUID, DEFAULT_THERMAL_LIQUID, area_m2, phase_check)
end

function InterfaceGMA(; area_m2=0.01, parameters...)
    return fluid_energy_interface(DEFAULT_GAS, DEFAULT_MOIST_AIR, area_m2, :none; parameters...)
end

function Interface2PMA(; area_m2=0.01, phase_check=:error, parameters...)
    return fluid_energy_interface(DEFAULT_TWO_PHASE_FLUID, DEFAULT_MOIST_AIR, area_m2, phase_check; parameters...)
end

function with_domain_parameters(component::EnergyInterface, parameters)
    return EnergyInterface(parameters[1], parameters[3], component.area_m2, component.humidity_input,
        component.humidity_spec, component.humidity, component.saturation_humidity, component.phase_check, component.input_check)
end

port_domains(::Interface2PG) = (TWO_PHASE_PORT..., GAS_PORT...)
port_domains(::Interface2PTL) = (TWO_PHASE_PORT..., TL_PORT...)
port_domains(::InterfaceGMA) = (GAS_PORT..., MOIST_AIR_PORT...)
port_domains(::Interface2PMA) = (TWO_PHASE_PORT..., MOIST_AIR_PORT...)
port_node_suffixes(::Interface2PG) = (TWO_PHASE_PORT_SUFFIXES..., GAS_PORT_SUFFIXES...)
port_node_suffixes(::Interface2PTL) = (TWO_PHASE_PORT_SUFFIXES..., TL_PORT_SUFFIXES...)
port_node_suffixes(::InterfaceGMA) = (GAS_PORT_SUFFIXES..., MOIST_AIR_PORT_SUFFIXES...)
port_node_suffixes(::Interface2PMA) = (TWO_PHASE_PORT_SUFFIXES..., MOIST_AIR_PORT_SUFFIXES...)
component_internals(::EnergyInterface) = 3
component_internals(::EnergyInterface{A,MoistAirProperties}) where {A} = 4
component_inputs(component::EnergyInterface) = Int(component.humidity_input)
is_linear(::EnergyInterface) = false

function limit_newton_step!(component::EnergyInterface, view, point, step)
    if component.left isa TwoPhaseFluid
        clip_two_phase_energy_steps!(step, view, 1)
    else
        clip_port_temperature_steps!(step, view, 1)
    end
    clip_newton_step!(step, port_node(view, 4), TL_NEWTON_TEMPERATURE_STEP_K)
    if component.right isa MoistAirProperties
        clip_newton_step!(step, port_node(view, 5), MOIST_AIR_NEWTON_HUMIDITY_STEP)
    end
    return nothing
end

# 뉴턴의 중간 추정값은 포화 영역을 통과할 수 있다. 해를 내보낼 때 상의 조건을 검사한다.
function check_interface_phase(component::EnergyInterface{TwoPhaseFluid,B}, view, point) where {B}
    if component.phase_check === :none
        return nothing
    end
    energy = across(point, view, 2)
    liquid, vapor = two_phase_saturation_energies(component.left, across(point, view, 1))
    invalid = B === ThermalLiquidFluid ? energy > liquid : energy < vapor
    if invalid
        message = B === ThermalLiquidFluid ? "liquid required at 2P interface" : "vapor required at 2P interface"
        if component.phase_check === :error
            throw(DomainError(energy, message))
        end
        @warn message energy_J_kg=energy maxlog=1
    end
    return nothing
end

# 포화 한계는 경계의 압력과 온도로 계산한다. 습구 온도의 하한은 건공기 에너지 수지가 정한다.
function interface_humidity_valid(component, pressure, temperature, setting)
    if !isfinite(setting) || setting < 0
        return false
    end
    air = component.right
    spec = component.humidity_spec
    saturation = component.saturation_humidity
    ratio = saturation_pressure_ratio(air, pressure, temperature)
    if spec === :relative_humidity
        return setting <= min(saturation, ratio)
    elseif spec === :mole_fraction
        return setting <= min(saturation / ratio, 1.0)
    elseif spec === :wet_bulb_temperature
        if setting <= 0 || setting > min(temperature, saturation_temperature(air, pressure, saturation))
            return false
        end
        wet = saturation_specific_humidity(air, pressure, setting, saturation)
        latent = moist_air_linear_lookup(air.temperatures_K, air.phase_change_enthalpy_J_kg, setting)
        rise = dry_air_enthalpy(air, temperature) - dry_air_enthalpy(air, setting)
        return wet * latent >= (1 - wet) * rise
    end
    limit = saturation_specific_humidity(air, pressure, temperature, saturation)
    if spec === :humidity_ratio
        return setting * (1 - limit) <= limit
    end
    return setting <= min(limit, 1.0)
end

function component_outputs!(outputs, component::EnergyInterface, view, point, mode)
    if component.left isa TwoPhaseFluid
        check_interface_phase(component, view, point)
    end
    if component.right isa MoistAirProperties && component.input_check !== :limit
        setting = component.humidity_input ? input(point, view, 1) : component.humidity
        if !interface_humidity_valid(component, across(point, view, 3), across(point, view, 4), setting)
            message = "humidity setting outside the physical range at MA interface"
            if component.input_check === :error
                throw(DomainError(setting, message))
            end
            @warn message setting maxlog=1
        end
    end
    return nothing
end

@inline function interface_enthalpy(gas::GasProperties, pressure, temperature, flux)
    speed = flux / gas_density(gas, temperature, pressure)
    return temperature, gas_enthalpy(gas, temperature) + speed^2 / 2
end

@inline function interface_enthalpy(fluid::TwoPhaseFluid, pressure, energy, flux)
    normalized, _, _ = two_phase_normalized_energy(fluid, energy, pressure)
    volume = two_phase_specific_volume(fluid, normalized, pressure)
    temperature = two_phase_temperature(fluid, normalized, pressure)
    return temperature, energy + pressure * volume + volume * abs(volume) * flux^2 / 2
end

@inline function interface_enthalpy(fluid::ThermalLiquidFluid, pressure, temperature, flux)
    density = tl_valid_property_dual(tl_density, fluid, pressure, temperature)
    energy = tl_valid_property_dual(tl_internal_energy, fluid, pressure, temperature)
    return temperature, energy + pressure / density + (flux / density)^2 / 2
end

@inline function stamp_interface_flows!(residual, jacobian, view, point)
    flow = view.internals[1]
    stamp_interface_mass!(residual, jacobian, view, flow, point.z[flow], 1.0)
    for i in 2:length(view.internals)
        port = i == 2 ? 2 : i + 1
        column = view.internals[i]
        add_flow!(residual, view, port, point.z[column])
        add_jacobian!(jacobian, port_node(view, port), column, 1.0)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::EnergyInterface, view, point, mode)
    stamp_interface_flows!(residual, jacobian, view, point)
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4),
        view.internals[1], view.internals[2], view.internals[3])
    values = (across(point, view, 1), across(point, view, 2), across(point, view, 3), across(point, view, 4),
        internal(point, view, 1), internal(point, view, 2), internal(point, view, 3))
    left_pressure, energy, right_pressure, temperature, flow, left_power, right_power = seed_duals(values)
    flux = flow / component.area_m2
    left_temperature, left_total = interface_enthalpy(component.left, left_pressure, energy, flux)
    _, right_total = interface_enthalpy(component.right, right_pressure, temperature, flux)
    balance = left_power + right_power - flow * (left_total - right_total)
    equations = (left_pressure - right_pressure, left_temperature - temperature, balance)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::EnergyInterface{A,MoistAirProperties},
        view, point, mode) where {A}
    stamp_interface_flows!(residual, jacobian, view, point)
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4), port_node(view, 5),
        view.internals[1], view.internals[2], view.internals[3], view.internals[4])
    values = (across(point, view, 1), across(point, view, 2), across(point, view, 3), across(point, view, 4),
        across(point, view, 5), internal(point, view, 1), internal(point, view, 2), internal(point, view, 3),
        internal(point, view, 4))
    left_pressure, energy, pressure, temperature, humidity, flow, left_power, right_power, vapor = seed_duals(values)
    area = component.area_m2
    air = component.right
    left_temperature, left_total = interface_enthalpy(component.left, left_pressure, energy, flow / area)
    right_total = moist_air_inner_total_enthalpy(air, pressure, temperature, humidity, -flow, area)
    balance = left_power + right_power - flow * (left_total - right_total)
    # 오른쪽으로 들어오는 질량 유량은 −ṁ이다. 정지 시에도 수증기 확산은 남는다.
    setting = component.humidity_input ? input(point, view, 1) : component.humidity
    outgoing = moist_air_specific_humidity(air, pressure, temperature, component.humidity_spec, setting;
        saturation_humidity=component.saturation_humidity)
    conductance = air.vapor_diffusivity_m2_s * air.atmospheric_air_density_kg_m3 * area / sqrt(4 * area / π)
    magnitude = sqrt(flow^2 + 4 * conductance^2)
    vapor_balance = vapor - (magnitude - flow) / 2 * humidity + (magnitude + flow) / 2 * outgoing
    equations = (left_pressure - pressure, left_temperature - temperature, balance, vapor_balance)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return nothing
end

const INTERFACE_MA_KEYS = (area=:area_m2, humidity_input=:humidity_input, humidity_spec=:humidity_spec,
    humidity=:humidity, RH_ws=:saturation_humidity, input_error_spec=:input_check)
register_network_component!("interface_2p_g", Interface2PG, (area=:area_m2, vapor_error_spec=:phase_check);
    symbol_keywords=(:phase_check,))
register_network_component!("interface_2p_tl", Interface2PTL, (area=:area_m2, liquid_error_spec=:phase_check);
    symbol_keywords=(:phase_check,))
register_network_component!("interface_g_ma", InterfaceGMA, INTERFACE_MA_KEYS; symbol_keywords=(:humidity_spec, :input_check))
register_network_component!("interface_2p_ma", Interface2PMA, merge(INTERFACE_MA_KEYS, (vapor_error_spec=:phase_check,));
    symbol_keywords=(:humidity_spec, :phase_check, :input_check))
