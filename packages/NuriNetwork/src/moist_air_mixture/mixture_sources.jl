# 혼합 습공기의 습기 원천, 미량 기체 원천, 압력 원천, 유량 원천.

"""
    mixture_moisture_inflow(air, added_kg_s, moisture_temperature_K, volume_temperature_K; vapor, vapor_from_liquid)
        -> (Φ [W], ṁ_w, ṁ_g, ṁ_d [kg/s])

습기 원천이 체적에 주는 유량이다. 수증기 원천은 `moisture_source_inflow`와 같다. 물방울 원천은 물방울을 따라갈 때만
ṁ_d = M, Φ = M h_d(T_S)이고 T_S는 원천 온도 (M ≥ 0) 또는 체적 온도 (M < 0)다.
"""
function mixture_moisture_inflow(air::MoistAirMixtureProperties, added_kg_s, moisture_temperature_K,
        volume_temperature_K; vapor, vapor_from_liquid)
    if vapor
        vapor_flow, energy_flow = moisture_source_inflow(air.moist_air, added_kg_s, moisture_temperature_K,
            volume_temperature_K; vapor, vapor_from_liquid)
        return energy_flow, vapor_flow, zero(vapor_flow), zero(vapor_flow)
    end
    # 물방울의 엔탈피 h_d = h_w − h_w_vap는 액체에서 나온 수증기의 엔탈피와 같다.
    droplet_flow, energy_flow = moisture_source_inflow(air.moist_air, added_kg_s, moisture_temperature_K,
        volume_temperature_K; vapor=true, vapor_from_liquid=true)
    if !air.tracks_droplets
        return zero(energy_flow), zero(droplet_flow), zero(droplet_flow), zero(droplet_flow)
    end
    return energy_flow, zero(droplet_flow), zero(droplet_flow), droplet_flow
end

"""
    mixture_trace_gas_inflow(air, added_kg_s, source_temperature_K, volume_temperature_K) -> (Φ, ṁ_w, ṁ_g, ṁ_d)

미량 기체 원천이 체적에 주는 유량이다. ṁ_g = M, Φ = M h_g(T_S)이고 T_S는 원천 온도 (M ≥ 0) 또는 체적 온도다.
미량 기체를 따라가지 않으면 0이다.
"""
function mixture_trace_gas_inflow(air::MoistAirMixtureProperties, added_kg_s, source_temperature_K,
        volume_temperature_K)
    zero_flow = zero(added_kg_s) * zero(volume_temperature_K)
    if !air.tracks_trace_gas
        return zero_flow, zero_flow, zero_flow, zero_flow
    end
    temperature_K = added_kg_s >= 0 ? zero(volume_temperature_K) + source_temperature_K : volume_temperature_K
    return added_kg_s * trace_gas_enthalpy(air, temperature_K), zero_flow, added_kg_s + zero_flow, zero_flow
end

# 원천 포트 (S)의 절점에 체적이 받는 유량의 반대를 더한다. flows는 S 절점 온도의 이중수다.
@inline function add_mixture_source_flows!(residual, jacobian, view, flows)
    energy_node = port_node(view, 1)
    for j in 1:4
        add_flow!(residual, view, j, -dual_value(flows[j]))
    end
    add_jacobian!(jacobian, energy_node, energy_node, -flows[1].partials[1])
    return nothing
end

port_domains(::MixtureComponent{MoistureSourceMA}) = MIXTURE_SOURCE_PORT
port_node_suffixes(::MixtureComponent{MoistureSourceMA}) = MIXTURE_SOURCE_PORT_SUFFIXES
component_inputs(component::MixtureComponent{MoistureSourceMA}) = component_inputs(component.base)

function evaluate!(residual, jacobian, component::MixtureComponent{MoistureSourceMA}, view, point, mode)
    base = component.base
    added_kg_s, moisture_temperature_K = moisture_source_setting(base, view, point)
    temperature, = seed_duals((across(point, view, 1),))
    flows = mixture_moisture_inflow(component.air, added_kg_s, moisture_temperature_K, temperature; vapor=base.vapor,
        vapor_from_liquid=base.vapor_from_liquid)
    add_mixture_source_flows!(residual, jacobian, view, flows)
    return nothing
end

mixture_defaults(::Type{TraceGasSourceMA}) = (; trace_gas_mass_flow_kg_s=0.0, temperature_spec=:atmospheric,
    trace_gas_temperature_K=293.15)

function checked_mixture_settings(::Type{TraceGasSourceMA}, settings)
    temperature_spec = liquid_choice(settings.temperature_spec, :temperature_spec, (:atmospheric, :specified))
    return (; trace_gas_mass_flow_kg_s=liquid_parameter(settings.trace_gas_mass_flow_kg_s, :trace_gas_mass_flow_kg_s),
        atmospheric_temperature=temperature_spec === :atmospheric,
        trace_gas_temperature_K=positive_liquid_parameter(settings.trace_gas_temperature_K, :trace_gas_temperature_K))
end

# 바탕 부품에는 물성 칸이 없다.
with_domain_parameters(component::MixtureComponent{TraceGasSourceMA}, port_parameters) =
    MixtureComponent(component.base, port_parameters[1], component.settings)

port_domains(::MixtureComponent{TraceGasSourceMA}) = MIXTURE_SOURCE_PORT
port_node_suffixes(::MixtureComponent{TraceGasSourceMA}) = MIXTURE_SOURCE_PORT_SUFFIXES
component_inputs(component::MixtureComponent{TraceGasSourceMA}) = component_inputs(component.base)

function evaluate!(residual, jacobian, component::MixtureComponent{TraceGasSourceMA}, view, point, mode)
    air = component.air
    settings = component.settings
    if component.base.controlled
        added_kg_s = input(point, view, 1)
        source_temperature_K = clamp(input(point, view, 2), air.minimum_temperature_K, air.maximum_temperature_K)
    else
        added_kg_s = settings.trace_gas_mass_flow_kg_s
        source_temperature_K =
            settings.atmospheric_temperature ? air.atmospheric_temperature_K : settings.trace_gas_temperature_K
    end
    temperature, = seed_duals((across(point, view, 1),))
    add_mixture_source_flows!(residual, jacobian, view,
        mixture_trace_gas_inflow(air, added_kg_s, source_temperature_K, temperature))
    return nothing
end

const MixtureFlowSource = Union{MixtureComponent{PressureSourceMA}, MixtureComponent{FlowRateSourceMA}}

# 압력·유량 원천의 내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ṁ_w, (5) ṁ_g, (6) ṁ_d, (7) ht_I, (8~10) 부품 안의 조성,
# 뒤에 내부 온도 (0, 2, 4개, 차례는 `moist_air_source_layout`과 같음).
mixture_source_temperature_count(base) = moist_air_source_layout(base.isentropic, base.outlet_temperatures) - 6
component_internals(component::MixtureFlowSource) = 10 + mixture_source_temperature_count(component.base)
component_inputs(component::MixtureFlowSource) = component_inputs(component.base)

function initial_internals(component::MixtureFlowSource)
    air = component.air
    return [0.0; mixture_two_port_start(air);
        fill(air.atmospheric_temperature_K, mixture_source_temperature_count(component.base))]
end

function limit_newton_step!(component::MixtureFlowSource, view, p, step)
    clip_mixture_port_steps!(step, view, 2)
    clip_mixture_inner_steps!(step, component.air, view, 7)
    for k in 11:component_internals(component)
        clip_newton_step!(step, view.internals[k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

function evaluate!(residual, jacobian, component::MixtureFlowSource, view, point, mode)
    # 이중수의 크기는 타입으로 정해야 하므로 내부 온도의 수로 가른다.
    count = mixture_source_temperature_count(component.base)
    if count == 4
        evaluate_mixture_source!(residual, jacobian, component, view, point, Val(14))
    elseif count == 2
        evaluate_mixture_source!(residual, jacobian, component, view, point, Val(12))
    else
        evaluate_mixture_source!(residual, jacobian, component, view, point, Val(10))
    end
    return nothing
end

function evaluate_mixture_source!(residual, jacobian, component::MixtureFlowSource, view, point, internal_count)
    air = component.air
    base = component.base
    internals = view.internals
    # A는 (ṁ, Φ_A, ṁ_w, ṁ_g, ṁ_d), B는 (−ṁ, Φ_B, −ṁ_w, −ṁ_g, −ṁ_d)를 받는다.
    add_mixture_port_flows!(residual, jacobian, view, point, 1,
        (internals[1], internals[2], internals[4], internals[5], internals[6]), 1.0)
    for (j, k, sign) in ((1, 1, -1.0), (2, 3, 1.0), (3, 4, -1.0), (4, 5, -1.0), (5, 6, -1.0))
        port = mixture_port(2, j)
        add_flow!(residual, view, port, sign * point.z[internals[k]])
        add_jacobian!(jacobian, port_node(view, port), internals[k], sign)
    end
    columns = gas_local_columns(view, Val(10), internal_count)
    z = seed_duals(gas_local_values(point, view, Val(10), internal_count))
    fractions = (z[18], z[19], z[20])
    temperatures = source_temperatures(z, Val(20))
    law = moist_air_source_law(base, air, view, point)
    source_equation = law(z[1], z[6], z[11], fractions, temperatures)
    convection_a = mixture_port_convection(air, base.area_a_m2, z[1], z[2], (z[3], z[4], z[5]),
        (z[11], z[12], z[14], z[15], z[16]), z[17], fractions)
    convection_b = mixture_port_convection(air, base.area_b_m2, z[6], z[7], (z[8], z[9], z[10]),
        (-z[11], z[13], -z[14], -z[15], -z[16]), z[17], fractions)
    balance_equation, temperature_equations = moist_air_source_balance(base, air, z[1], z[6], z[11], z[12], z[13],
        z[17], fractions, temperatures)
    stamp_dual_rows!(residual, jacobian, internals, columns,
        (source_equation, balance_equation, convection_a..., convection_b..., temperature_equations...))
    return nothing
end
