# 511a 상 분리 수액기. 액체와 증기가 함께 있는 원통 용기를 다룬다.
"""
    ReceiverAccumulator2P(; volume_m3=1, tank_area_m2=0.5, initial_pressure_Pa=101325,
        initial_liquid_fraction=0.5, subcooling_K=0, superheating_K=0, model=:conservative, ...)

상부 AV, 하부 AL, 상부 BV, 하부 BL과 벽 H 순서로 연결한다. 출력 L = mₗvₗ/(mₗvₗ + mᵥvᵥ).
두 상의 질량식은 dmᵢ/dt = Σṁᵢ ± ṁ상변화, 에너지식은 d(mᵢuᵢ)/dt = ΣΦᵢ + Qᵢ ± Φ상변화다.
기본 모드는 에너지를 보존한다. :simscape_r2026a는 열용량에 포화 체적 10⁻⁴ V를 더한다.
액체·증기가 모두 남고 액체 체적비가 0.05~0.95인 구간을 지원한다.
"""
struct ReceiverAccumulator2P <: Component
    volume_m3::Float64
    tank_area_m2::Float64
    areas_m2::NTuple{4,Float64}
    hc_liquid::Float64
    hc_vapor::Float64
    time_constant_s::Float64
    initial_pressure_Pa::Float64
    initial_liquid_fraction::Float64
    subcooling_K::Float64
    superheating_K::Float64
    regularized::Bool
    fluid::TwoPhaseFluid
end

function ReceiverAccumulator2P(; volume_m3=1, tank_area_m2=0.5, area_AV_m2=0.01, area_AL_m2=0.01,
        area_BV_m2=0.01, area_BL_m2=0.01, hc_liquid=100, hc_vapor=20, time_constant_s=0.1,
        initial_pressure_Pa=101325, initial_liquid_fraction=0.5, subcooling_K=0, superheating_K=0,
        model=:conservative)
    volume = positive_liquid_parameter(volume_m3, :volume_m3)
    area = positive_area_parameter(tank_area_m2, :tank_area_m2)
    ports = (positive_area_parameter(area_AV_m2, :area_AV_m2), positive_area_parameter(area_AL_m2, :area_AL_m2),
        positive_area_parameter(area_BV_m2, :area_BV_m2), positive_area_parameter(area_BL_m2, :area_BL_m2))
    liquid = positive_liquid_parameter(hc_liquid, :hc_liquid)
    vapor = positive_liquid_parameter(hc_vapor, :hc_vapor)
    duration = positive_liquid_parameter(time_constant_s, :time_constant_s)
    pressure = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    fraction = two_phase_fraction_parameter(initial_liquid_fraction, :initial_liquid_fraction)
    subcool = liquid_parameter(subcooling_K, :subcooling_K)
    superheat = liquid_parameter(superheating_K, :superheating_K)
    if fraction < 0.05 || fraction > 0.95 || subcool < 0 || superheat < 0
        throw(ArgumentError("receiver requires two separated zones and nonnegative temperature differences"))
    end
    if model !== :conservative && model !== :simscape_r2026a
        throw(ArgumentError("unknown receiver model"))
    end
    return ReceiverAccumulator2P(volume, area, ports, liquid, vapor, duration, pressure, fraction, subcool,
        superheat, model === :simscape_r2026a, DEFAULT_TWO_PHASE_FLUID)
end

function with_domain_parameters(component::ReceiverAccumulator2P, parameters)
    return ReceiverAccumulator2P(component.volume_m3, component.tank_area_m2, component.areas_m2,
        component.hc_liquid, component.hc_vapor, component.time_constant_s, component.initial_pressure_Pa,
        component.initial_liquid_fraction, component.subcooling_K, component.superheating_K,
        component.regularized, parameters[1])
end

port_domains(::ReceiverAccumulator2P) = (TWO_PHASE_TWO_PORTS..., TWO_PHASE_TWO_PORTS..., Thermal)
port_node_suffixes(::ReceiverAccumulator2P) = (TWO_PHASE_TWO_PORT_SUFFIXES..., TWO_PHASE_TWO_PORT_SUFFIXES..., "")
component_states(::ReceiverAccumulator2P) = 5
component_internals(::ReceiverAccumulator2P) = 8
component_outputs(::ReceiverAccumulator2P) = 1
is_linear(::ReceiverAccumulator2P) = false
has_state_dependent_coefficients(::ReceiverAccumulator2P) = true

function limit_newton_step!(::ReceiverAccumulator2P, view, point, step)
    return clip_two_phase_energy_steps!(step, view, 4)
end

function initial_states(component::ReceiverAccumulator2P)
    fluid = component.fluid
    pressure = component.initial_pressure_Pa
    if pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
        throw(ArgumentError("receiver pressure outside fluid tables"))
    end
    liquid, vapor = two_phase_saturation_energies(fluid, pressure)
    if component.subcooling_K > 0
        liquid = two_phase_initial_energy(fluid, pressure, :temperature, component.subcooling_K; subcool_superheat=-1)
    end
    if component.superheating_K > 0
        vapor = two_phase_initial_energy(fluid, pressure, :temperature, component.superheating_K; subcool_superheat=1)
    end
    if liquid < fluid.minimum_internal_energy_J_kg || vapor > fluid.maximum_internal_energy_J_kg
        throw(ArgumentError("receiver initial energies outside fluid tables"))
    end
    level = component.initial_liquid_fraction
    liquid_mass = level * component.volume_m3 / two_phase_state_volume(fluid, liquid, pressure)
    vapor_mass = (1 - level) * component.volume_m3 / two_phase_state_volume(fluid, vapor, pressure)
    return [pressure, liquid_mass, vapor_mass, liquid, vapor]
end

function receiver_zones(component, pressure, liquid_mass, vapor_mass, liquid, vapor)
    fluid = component.fluid
    liquid_norm, liquid_sat, vapor_sat = two_phase_normalized_energy(fluid, liquid, pressure)
    vapor_norm, _, _ = two_phase_normalized_energy(fluid, vapor, pressure)
    # 상변화가 진행되는 동안에도 체적과 출구 유체는 각 단일상의 포화 한계를 따른다.
    liquid_norm = min(liquid_norm, 0.0)
    vapor_norm = max(vapor_norm, 1.0)
    liquid_volume = two_phase_specific_volume(fluid, liquid_norm, pressure)
    vapor_volume = two_phase_specific_volume(fluid, vapor_norm, pressure)
    occupied = liquid_mass * liquid_volume + vapor_mass * vapor_volume
    level = liquid_mass * liquid_volume / occupied
    liquid_temperature = two_phase_temperature(fluid, liquid_norm, pressure)
    vapor_temperature = two_phase_temperature(fluid, vapor_norm, pressure)
    area = component.tank_area_m2
    side = 2 * component.volume_m3 * sqrt(pi / area)
    liquid_wall = (area + level * side) * component.hc_liquid
    vapor_wall = (area + (1 - level) * side) * component.hc_vapor
    return (; pressure, liquid_mass, vapor_mass, liquid, vapor, liquid_norm, vapor_norm, liquid_sat,
        vapor_sat, liquid_volume, vapor_volume, occupied, level, liquid_temperature, vapor_temperature,
        liquid_wall, vapor_wall)
end

function receiver_zones(component, view, point)
    return receiver_zones(component, state(point, view, 1), state(point, view, 2), state(point, view, 3),
        state(point, view, 4), state(point, view, 5))
end

function evaluate!(residual, jacobian, component::ReceiverAccumulator2P, view, point, mode)
    zones = receiver_zones(component, view, point)
    for i in 1:4
        mass_port = 2 * i - 1
        energy_port = 2 * i
        mass_column = view.internals[mass_port]
        energy_column = view.internals[energy_port]
        columns = (port_node(view, mass_port), port_node(view, energy_port), mass_column, energy_column)
        values = (across(point, view, mass_port), across(point, view, energy_port),
            point.z[mass_column], point.z[energy_column])
        pressure, energy, flow, power = seed_duals(values)
        add_flow!(residual, view, mass_port, flow.value)
        add_flow!(residual, view, energy_port, power.value)
        add_jacobian!(jacobian, columns[1], mass_column, 1.0)
        add_jacobian!(jacobian, columns[2], energy_column, 1.0)
        area = component.areas_m2[i]
        volume = isodd(i) ? zones.vapor_volume : zones.liquid_volume
        internal_energy = isodd(i) ? max(zones.vapor, zones.vapor_sat) : min(zones.liquid, zones.liquid_sat)
        enthalpy = internal_energy + zones.pressure * volume + (flow * volume / area)^2 / 2
        convection = two_phase_port_convection(component.fluid, area, pressure, energy, flow, power, enthalpy)
        stamp_dual_rows!(residual, jacobian, (mass_column, energy_column), columns,
            (pressure - zones.pressure, convection))
    end
    wall = across(point, view, 9)
    heat = zones.liquid_wall * (wall - zones.liquid_temperature) + zones.vapor_wall * (wall - zones.vapor_temperature)
    add_flow!(residual, view, 9, heat)
    add_jacobian!(jacobian, port_node(view, 9), port_node(view, 9), zones.liquid_wall + zones.vapor_wall)
    return nothing
end

# 응축수는 포화 액체, 증발분은 포화 증기 엔탈피를 나른다.
function receiver_rates(component, zones, wall, flows, powers, inlet_energies)
    fluid = component.fluid
    pressure = zones.pressure
    liquid_sat_volume = two_phase_specific_volume(fluid, 0.0, pressure)
    vapor_sat_volume = two_phase_specific_volume(fluid, 1.0, pressure)
    liquid_sat = zones.liquid_sat + pressure * liquid_sat_volume
    vapor_sat = zones.vapor_sat + pressure * vapor_sat_volume
    latent = vapor_sat - liquid_sat
    if latent <= 0 || zones.liquid_mass <= 0 || zones.vapor_mass <= 0
        throw(DomainError(pressure, "receiver requires a liquid and a vapor zone below critical pressure"))
    end
    liquid_h = zones.liquid + pressure * zones.liquid_volume
    vapor_h = zones.vapor + pressure * zones.vapor_volume
    evaporation = zones.liquid_mass * max(liquid_h - liquid_sat, 0.0) / (latent * component.time_constant_s)
    condensation = zones.vapor_mass * max(vapor_sat - vapor_h, 0.0) / (latent * component.time_constant_s)
    interface_heat = component.tank_area_m2 * (zones.vapor_temperature - zones.liquid_temperature) /
        (1 / component.hc_liquid + 1 / component.hc_vapor)
    liquid_heat = zones.liquid_wall * (wall - zones.liquid_temperature)
    vapor_heat = zones.vapor_wall * (wall - zones.vapor_temperature)
    liquid_rate = condensation - evaporation
    liquid_power = liquid_heat + interface_heat + condensation * liquid_sat - evaporation * vapor_sat
    # 유입 절점의 건도로 질량을 나눈다. 잔여 에너지는 질량 비율로 나눠 합을 보존한다.
    for i in 1:4
        flow = flows[i]
        power = powers[i]
        if flow > 0
            quality = clamp((inlet_energies[i] - zones.liquid_sat) / (zones.vapor_sat - zones.liquid_sat), 0.0, 1.0)
            liquid_rate += (1 - quality) * flow
            liquid_power += (1 - quality) * (power - quality * flow * latent)
        elseif iseven(i)
            liquid_rate += flow
            liquid_power += power
        end
    end
    total_rate = sum(flows)
    total_power = sum(powers) + liquid_heat + vapor_heat
    vapor_rate = total_rate - liquid_rate
    vapor_power = total_power - liquid_power
    buffer = component.regularized ? component.volume_m3 * 1e-4 : 0.0
    liquid_capacity = zones.liquid_mass + buffer / liquid_sat_volume
    vapor_capacity = zones.vapor_mass + buffer / vapor_sat_volume
    liquid_change = (liquid_power - liquid_rate * zones.liquid) / liquid_capacity
    vapor_change = (vapor_power - vapor_rate * zones.vapor) / vapor_capacity
    # 체적 가중 밀도 미분표와 질량 보정으로 공통 압력을 구한다.
    liquid_p, liquid_u = two_phase_density_slopes(fluid, zones.liquid_norm, pressure)
    vapor_p, vapor_u = two_phase_density_slopes(fluid, zones.vapor_norm, pressure)
    pressure_slope = zones.level * liquid_p + (1 - zones.level) * vapor_p
    energy_slope = zones.level * liquid_u + (1 - zones.level) * vapor_u
    mass = zones.liquid_mass + zones.vapor_mass
    average_energy = (zones.liquid_mass * zones.liquid + zones.vapor_mass * zones.vapor) / mass
    average_change = (total_power - average_energy * total_rate) / mass
    correction = (mass - mass * component.volume_m3 / zones.occupied) / 0.1
    pressure_rate = ((total_rate + correction) / component.volume_m3 - energy_slope * average_change) / pressure_slope
    return (pressure_rate, liquid_rate, vapor_rate, liquid_change, vapor_change)
end

function state_derivatives!(dx, component::ReceiverAccumulator2P, view, point, mode)
    zones = receiver_zones(component, view, point)
    flows = ntuple(i -> internal(point, view, 2 * i - 1), 4)
    powers = ntuple(i -> internal(point, view, 2 * i), 4)
    inlet_energies = ntuple(i -> across(point, view, 2 * i), 4)
    rates = receiver_rates(component, zones, across(point, view, 9), flows, powers, inlet_energies)
    for i in 1:5
        dx[view.states[i]] = rates[i]
    end
    return nothing
end

function component_outputs!(outputs, component::ReceiverAccumulator2P, view, point, mode)
    zones = receiver_zones(component, view, point)
    fluid = component.fluid
    if zones.level < 0.05 || zones.level > 0.95
        throw(DomainError(zones.level, "receiver outside supported two-zone volume fraction"))
    end
    if zones.pressure < fluid.minimum_pressure_Pa || zones.pressure > fluid.maximum_pressure_Pa ||
            zones.liquid < fluid.minimum_internal_energy_J_kg || zones.vapor > fluid.maximum_internal_energy_J_kg
        throw(DomainError(zones.pressure, "receiver state outside fluid tables"))
    end
    outputs[view.outputs[1]] = zones.level
    return nothing
end

register_network_component!("receiver_accumulator_2p", ReceiverAccumulator2P,
    (volume=:volume_m3, tank_area=:tank_area_m2, area_AV=:area_AV_m2, area_AL=:area_AL_m2,
        area_BV=:area_BV_m2, area_BL=:area_BL_m2, hc_liq=:hc_liquid, hc_vap=:hc_vapor,
        tau_vap_cond=:time_constant_s, p_init=:initial_pressure_Pa, V_frac_liq_init=:initial_liquid_fraction,
        delta_T_sub_init=:subcooling_K, delta_T_sup_init=:superheating_K, model=:model);
    symbol_keywords=(:model,))
