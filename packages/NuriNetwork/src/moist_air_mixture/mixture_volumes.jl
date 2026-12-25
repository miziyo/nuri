# 혼합 습공기의 체적 부품: 체적실, 관, 기계 변환기.
#
# 상태는 (p, T, x_w, x_g, r_d)이고 변위를 계산하는 변환기는 변위가 여섯째다. 포트 차례는 (습공기 포트 5개씩, 기계 포트,
# 열 포트, 원천 포트 4개)다. 내부 미지수는 (포트 유량, Q_H, 원천 유량 4개) 차례다.

const MixtureVolume = Union{MixtureComponent{ConstantVolumeChamberMA}, MixtureComponent{PipeMA},
    MixtureComponent{MechanicalConverterMA{MechanicalTranslational}},
    MixtureComponent{MechanicalConverterMA{MechanicalRotational}}}

const MIXTURE_VOLUME_DEFAULTS = (; evaporation_time_constant_s=1e-3, fraction_entrained=1.0,
    trace_gas_spec=:mass_fraction, initial_trace_gas=0.001, initial_droplets=0.0, trace_gas_mass_flow_kg_s=0.0,
    trace_gas_temperature_spec=:atmospheric, trace_gas_temperature_K=293.15)

function checked_volume_settings(settings)
    temperature_spec = liquid_choice(settings.trace_gas_temperature_spec, :trace_gas_temperature_spec,
        (:atmospheric, :specified))
    return (; evaporation_time_constant_s=positive_liquid_parameter(settings.evaporation_time_constant_s,
            :evaporation_time_constant_s),
        fraction_entrained=mixture_share(settings.fraction_entrained, :fraction_entrained),
        trace_gas_spec=liquid_choice(settings.trace_gas_spec, :trace_gas_spec, TRACE_GAS_SPECS),
        initial_trace_gas=mixture_share(settings.initial_trace_gas, :initial_trace_gas),
        initial_droplets=mixture_nonnegative(settings.initial_droplets, :initial_droplets),
        trace_gas_mass_flow_kg_s=liquid_parameter(settings.trace_gas_mass_flow_kg_s, :trace_gas_mass_flow_kg_s),
        atmospheric_trace_gas_temperature=temperature_spec === :atmospheric,
        trace_gas_temperature_K=positive_liquid_parameter(settings.trace_gas_temperature_K, :trace_gas_temperature_K))
end

const MixtureVolumeBase = Union{ConstantVolumeChamberMA, PipeMA, MechanicalConverterMA}

mixture_defaults(::Type{<:MixtureVolumeBase}) = MIXTURE_VOLUME_DEFAULTS
checked_mixture_settings(::Type{<:MixtureVolumeBase}, settings) = checked_volume_settings(settings)

# 습공기 포트의 수와 포트 하나의 내부 미지수 수, 기계 포트의 분야.
mixture_port_count(base::ConstantVolumeChamberMA) = chamber_port_count(base)
mixture_port_count(::PipeMA) = 2
mixture_port_count(::MechanicalConverterMA) = 1
port_internal_count(::MixtureVolumeBase) = 5
port_internal_count(::PipeMA) = 8
mechanical_domains(::MixtureVolumeBase) = ()
mechanical_domains(::MechanicalConverterMA{D}) where {D} = (D, D)

has_mixture_source_port(component::MixtureVolume) = component.base.moisture_source.mode === :controlled
mixture_heat_port(component::MixtureVolume) =
    5 * mixture_port_count(component.base) + length(mechanical_domains(component.base)) + 1
mixture_heat_column(component::MixtureVolume, view) =
    view.internals[mixture_port_count(component.base) * port_internal_count(component.base) + 1]
mixture_source_columns(view) = ntuple(j -> view.internals[end - 4 + j], Val(4))

function port_domains(component::MixtureVolume)
    ports = ntuple(i -> MIXTURE_PORT[mod1(i, 5)], 5 * mixture_port_count(component.base))
    source = has_mixture_source_port(component) ? MIXTURE_SOURCE_PORT : ()
    return (ports..., mechanical_domains(component.base)..., Thermal, source...)
end

function port_node_suffixes(component::MixtureVolume)
    ports = ntuple(i -> MIXTURE_PORT_SUFFIXES[mod1(i, 5)], 5 * mixture_port_count(component.base))
    source = has_mixture_source_port(component) ? MIXTURE_SOURCE_PORT_SUFFIXES : ()
    return (ports..., map(_ -> "", mechanical_domains(component.base))..., "", source...)
end

component_internals(component::MixtureVolume) =
    mixture_port_count(component.base) * port_internal_count(component.base) + 1 +
    (has_mixture_source_port(component) ? 4 : 0)
component_inputs(component::MixtureVolume) = component_inputs(component.base)
component_states(component::MixtureVolume) = component_states(component.base) + 2
component_outputs(::MixtureVolume) = 10
has_state_dependent_coefficients(::MixtureVolume) = true

function initial_states(component::MixtureVolume)
    base = component.base
    air = component.air
    settings = component.settings
    pressure_Pa = base.initial_pressure_Pa
    temperature_K = base.initial_temperature_K
    x_w, x_g = mixture_mass_fractions(air, pressure_Pa, temperature_K, base.humidity_spec, base.initial_humidity,
        settings.trace_gas_spec, settings.initial_trace_gas; saturation_humidity=base.saturation_humidity)
    droplets = air.tracks_droplets ? settings.initial_droplets : 0.0
    states = [pressure_Pa, temperature_K, x_w, x_g, droplets]
    if component_states(component) == 6
        push!(states, base.initial_displacement)
    end
    return states
end

# 습공기 포트의 절점은 체적의 시작 상태에서 Newton을 시작한다. 공칭값 (1기압)에서 시작하면 고압 탱크에 이은 밸브가 수렴하지 못한다.
initial_across(component::MixtureVolume) =
    repeat(initial_states(component)[1:5], mixture_port_count(component.base))

initial_internals(component::MixtureVolume) = zeros(component_internals(component))

function initial_internals(component::MixtureComponent{PipeMA})
    base = component.base
    values = zeros(component_internals(component))
    for k in 1:2
        # 막힘 압력은 관 압력의 절반에서 시작한다.
        values[8 * k - 2] = base.initial_pressure_Pa
        values[8 * k - 1] = base.initial_pressure_Pa / 2
        values[8 * k] = base.initial_temperature_K
    end
    return values
end

function limit_newton_step!(component::MixtureVolume, view, p, step)
    clip_mixture_port_steps!(step, view, mixture_port_count(component.base))
    if component.base isa PipeMA
        for k in 1:2
            clip_newton_step!(step, view.internals[8 * k], TL_NEWTON_TEMPERATURE_STEP_K)
        end
    end
    return nothing
end

# 체적의 조성 상태 (x_w, x_g, r_d).
@inline volume_fractions(point, view) = (state(point, view, 3), state(point, view, 4), state(point, view, 5))

newton_step_scale(component::MixtureComponent{PipeMA}, view, p, step) =
    pipe_ma_step_scale(component.base, component.air, view, p, step, outflow_fractions(volume_fractions(p, view)),
        ntuple(k -> (view.internals[8 * k - 7], view.internals[8 * k - 2], view.internals[8 * k - 1]), Val(2)))

# 포트 면적 [m²]. 관은 두 포트가 같다.
volume_port_area(base::ConstantVolumeChamberMA, k) = base.areas_m2[k]
volume_port_area(base::MechanicalConverterMA, k) = base.port_area_m2

# 유동 저항이 없는 포트 k: p = p_I와 대류 식 넷.
@inline function evaluate_mixture_volume_port!(residual, jacobian, component::MixtureVolume, view, point, k)
    air = component.air
    columns = ntuple(j -> view.internals[5 * (k - 1) + j], Val(5))
    add_mixture_port_flows!(residual, jacobian, view, point, k, columns, 1.0)
    nodes = ntuple(j -> port_node(view, mixture_port(k, j)), Val(5))
    values = (ntuple(j -> across(point, view, mixture_port(k, j)), Val(5))..., map(c -> point.z[c], columns)...)
    z = seed_duals(values)
    flows = ntuple(j -> z[5 + j], Val(5))
    area_m2 = volume_port_area(component.base, k)
    fractions = volume_fractions(point, view)
    inner_total_enthalpy = moist_air_inner_total_enthalpy(air, state(point, view, 1), state(point, view, 2), fractions,
        flows[1], area_m2)
    convection = mixture_port_convection(air, area_m2, z[1], z[2], (z[3], z[4], z[5]), flows, inner_total_enthalpy,
        outflow_fractions(fractions))
    stamp_dual_rows!(residual, jacobian, columns, (nodes..., columns...),
        (z[1] - state(point, view, 1), convection...))
    return nothing
end

# 관의 포트 k: 운동량, 대류 식 넷, 이음, 막힘, 단열. 내부 미지수는 (유량 5개, p_X, p_X,ch, T_XI)다.
@inline function evaluate_mixture_volume_port!(residual, jacobian, component::MixtureComponent{PipeMA}, view, point,
        k)
    air = component.air
    base = component.base
    rows = ntuple(j -> view.internals[8 * (k - 1) + j], Val(8))
    columns = ntuple(j -> rows[j], Val(5))
    add_mixture_port_flows!(residual, jacobian, view, point, k, columns, 1.0)
    nodes = ntuple(j -> port_node(view, mixture_port(k, j)), Val(5))
    z = seed_duals((ntuple(j -> across(point, view, mixture_port(k, j)), Val(5))..., map(c -> point.z[c], rows)...))
    flows = ntuple(j -> z[5 + j], Val(5))
    fractions = volume_fractions(point, view)
    momentum_equation, blend_equation, choked_equation, adiabatic_equation, inner_total_enthalpy =
        pipe_ma_port_equations(base, air, state(point, view, 1), state(point, view, 2), fractions, z[1], flows[1],
            z[11], z[12], z[13])
    convection = mixture_port_convection(air, base.area_m2, z[1], z[2], (z[3], z[4], z[5]), flows,
        inner_total_enthalpy, outflow_fractions(fractions); length_scale_m=pipe_ma_length_scale(base))
    stamp_dual_rows!(residual, jacobian, rows, (nodes..., rows...),
        (momentum_equation, convection..., blend_equation, choked_equation, adiabatic_equation))
    return nothing
end

# 열 포트: T_H = T_I.
@inline function evaluate_mixture_heat!(residual, jacobian, component::MixtureVolume, view, point, heat_port,
        heat_column)
    residual[heat_column] += across(point, view, heat_port) - state(point, view, 2)
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), 1.0)
    return nothing
end

# 관의 열 포트: Q_H = `moist_air_pipe_heat`. 변수는 (A 절점 T, x 셋, B 절점 T, x 셋, T_H, ṁ_A, ṁ_B, Q_H)다.
@inline function evaluate_mixture_heat!(residual, jacobian, component::MixtureComponent{PipeMA}, view, point,
        heat_port, heat_column)
    columns = (ntuple(j -> port_node(view, j + 1), Val(4))..., ntuple(j -> port_node(view, j + 6), Val(4))...,
        port_node(view, heat_port), view.internals[1], view.internals[9], heat_column)
    z = seed_duals(map(c -> point.z[c], columns))
    heat, _, _ = moist_air_pipe_heat(component.base, component.air, state(point, view, 1), state(point, view, 2),
        volume_fractions(point, view), z[10], z[11], z[1], (z[2], z[3], z[4]), z[5], (z[6], z[7], z[8]), z[9])
    stamp_dual_rows!(residual, jacobian, (heat_column,), columns, (z[12] - heat,))
    return nothing
end

# 기계 포트의 힘.
evaluate_mixture_interface!(residual, component::MixtureVolume, view, point) = nothing

const MixtureConverter = Union{MixtureComponent{MechanicalConverterMA{MechanicalTranslational}},
    MixtureComponent{MechanicalConverterMA{MechanicalRotational}}}

# R (포트 6)에서 C (포트 7)로 흐르는 힘 (토크) G (p_env − p_I).
function evaluate_mixture_interface!(residual, component::MixtureConverter, view, point)
    base = component.base
    force = base.gain * (base.used_environment_pressure_Pa - state(point, view, 1))
    add_flow!(residual, view, 6, force)
    add_flow!(residual, view, 7, -force)
    return nothing
end

function evaluate!(residual, jacobian, component::MixtureVolume, view, point, mode)
    for k in 1:mixture_port_count(component.base)
        evaluate_mixture_volume_port!(residual, jacobian, component, view, point, k)
    end
    evaluate_mixture_interface!(residual, component, view, point)

    heat_port = mixture_heat_port(component)
    heat_column = mixture_heat_column(component, view)
    add_flow!(residual, view, heat_port, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    evaluate_mixture_heat!(residual, jacobian, component, view, point, heat_port, heat_column)
    if !has_mixture_source_port(component)
        return nothing
    end
    # S 포트: 온도와 조성이 체적 상태와 같다. 들어오는 (Φ_S, ṁ_w, ṁ_g, ṁ_d)가 내부 미지수다.
    columns = mixture_source_columns(view)
    for j in 1:4
        port = heat_port + j
        add_flow!(residual, view, port, point.z[columns[j]])
        add_jacobian!(jacobian, port_node(view, port), columns[j], 1.0)
        residual[columns[j]] += across(point, view, port) - state(point, view, j + 1)
        add_jacobian!(jacobian, columns[j], port_node(view, port), 1.0)
    end
    return nothing
end

"""
    volume_source_inflow(component, view, point) -> (Φ_S [W], ṁ_w, ṁ_g, ṁ_d [kg/s])

체적이 습기·미량 기체 원천에서 받는 유량이다: S 포트의 내부 미지수 또는 부품 안의 상수 원천.
"""
function volume_source_inflow(component::MixtureVolume, view, point)
    source = component.base.moisture_source
    if source.mode === :controlled
        return map(c -> point.z[c], mixture_source_columns(view))
    end
    zero_flow = zero(state(point, view, 2))
    if source.mode === :none
        return zero_flow, zero_flow, zero_flow, zero_flow
    end
    air = component.air
    settings = component.settings
    temperature_K = state(point, view, 2)
    moisture_temperature_K =
        source.atmospheric_temperature ? air.atmospheric_temperature_K : source.moisture_temperature_K
    trace_temperature_K = settings.atmospheric_trace_gas_temperature ? air.atmospheric_temperature_K :
        settings.trace_gas_temperature_K
    moisture = mixture_moisture_inflow(air, source.moisture_mass_flow_kg_s, moisture_temperature_K, temperature_K;
        vapor=source.vapor, vapor_from_liquid=source.vapor_from_liquid)
    trace = mixture_trace_gas_inflow(air, settings.trace_gas_mass_flow_kg_s, trace_temperature_K, temperature_K)
    return map(+, moisture, trace)
end

# 지금 체적 [m³]과 체적 변화율 [m³/s].
volume_size(base::ConstantVolumeChamberMA, view, point) = (base.volume_m3, 0.0)
volume_size(base::PipeMA, view, point) = (pipe_ma_volume(base), 0.0)
function volume_size(base::MechanicalConverterMA, view, point)
    displacement = base.displacement_input ? input(point, view, 1) : state(point, view, 6)
    return base.dead_volume_m3 + base.gain * displacement, base.gain * (across(point, view, 6) - across(point, view, 7))
end

# 벽 응결 유량 [kg/s]과 응결수의 에너지 [W]. 관만 0이 아니다.
volume_wall_condensation(::MixtureVolume, view, point) = (0.0, 0.0)
function volume_wall_condensation(component::MixtureComponent{PipeMA}, view, point)
    _, wall_condensation, wall_energy = moist_air_pipe_heat(component.base, component.air, state(point, view, 1),
        state(point, view, 2), volume_fractions(point, view), point.z[view.internals[1]], point.z[view.internals[9]],
        across(point, view, 2), node_fractions(point, view, 1), across(point, view, 7),
        node_fractions(point, view, 2), across(point, view, mixture_heat_port(component)))
    return wall_condensation, wall_energy
end

"""
    mixture_phase_change(component, volume_m3, p, T, x) -> (ṁ_cond, ṁ_evap [kg/s])

체적 안의 응결과 물방울 증발이다. x_ws는 `mixture_saturation_humidity`, ρ = p/(R T)일 때
- ṁ_cond = blend(0, x_w − x_ws, 0, 0.01 x_ws, x_w − x_ws) ρ V/τ_cond,
- ṁ_evap = blend(0, x_ws − x_w, 0, 0.01 x_ws, x_ws − x_w)/x_ws · r_d ρ V/τ_evap (물방울을 따라갈 때만)다.
"""
function mixture_phase_change(component::MixtureVolume, volume_m3, p, T, x::MixtureFractions)
    air = component.air
    base = component.base
    saturation = mixture_saturation_humidity(air, p, T, base.saturation_humidity, x[2] / dry_air_mass_fraction(x))
    gas_mass = p / (moist_air_gas_constant(air, x) * T) * volume_m3
    width = MOIST_AIR_CONDENSATION_WIDTH * saturation
    excess = x[1] - saturation
    condensation = smooth_blend(0.0, excess, 0.0, width, excess) * gas_mass / base.condensation_time_constant_s
    if !air.tracks_droplets
        return condensation, zero(condensation)
    end
    evaporation = smooth_blend(0.0, -excess, 0.0, width, -excess) / saturation * x[3] * gas_mass /
        component.settings.evaporation_time_constant_s
    return condensation, evaporation
end

# 응결수 가운데 습공기에 물방울로 남는 비율. 물방울을 따라가지 않으면 모두 빠져나간다.
entrained_share(component::MixtureVolume) =
    component.air.tracks_droplets ? component.settings.fraction_entrained : 0.0

"""
    mixture_volume_rates(air, volume_m3, volume_rate_m3_s, p, T, x, mass, energy, vapor, trace, droplets)
        -> (ṗ, Ṫ, ẋ_w, ẋ_g, ṙ_d)

혼합 습공기 체적의 보존식이다. 유량 합은 응결과 증발을 넣은 값이고 질량 합은 물방울을 세지 않는다.
- 에너지: Ṫ (c_p/R − 1) p V/T + u_a ṁ + (u_w − u_a) ṁ_w + (u_g − u_a) ṁ_g + h_d ṁ_d = Φ − p dV/dt,
- 질량: (ṗ − Ṫ p/T) V/(R T) − R_a/R ṁ + (R_a − R_w)/R ṁ_w + (R_a − R_g)/R ṁ_g + ρ dV/dt = 0,
- 조성: ẋ ρ V + x ṁ = ṁ_x (수증기, 미량 기체, 물방울).
"""
function mixture_volume_rates(air::MoistAirMixtureProperties, volume_m3, volume_rate_m3_s, p, T, x, mass, energy,
        vapor, trace, droplets)
    R_a = air.dry_air_gas_constant_J_kgK
    R_w = air.vapor_gas_constant_J_kgK
    R_g = air.trace_gas_constant_J_kgK
    gas_constant = moist_air_gas_constant(air, x)
    density = p / (gas_constant * T)
    specific_heat = moist_air_specific_heat(air, T, x)
    air_energy = dry_air_enthalpy(air.moist_air, T) - R_a * T
    vapor_energy = water_vapor_enthalpy(air.moist_air, T) - R_w * T
    trace_energy = trace_gas_enthalpy(air, T) - R_g * T
    energy_balance = energy - p * volume_rate_m3_s - air_energy * mass - (vapor_energy - air_energy) * vapor -
        (trace_energy - air_energy) * trace - condensed_water_enthalpy(air, T) * droplets
    temperature_rate = energy_balance * T / ((specific_heat / gas_constant - 1) * p * volume_m3)
    mass_balance = (R_a * mass - (R_a - R_w) * vapor - (R_a - R_g) * trace) / gas_constant -
        density * volume_rate_m3_s
    pressure_rate = mass_balance * gas_constant * T / volume_m3 + temperature_rate * p / T
    gas_mass = density * volume_m3
    return pressure_rate, temperature_rate, (vapor - x[1] * mass) / gas_mass, (trace - x[2] * mass) / gas_mass,
        (droplets - x[3] * mass) / gas_mass
end

function state_derivatives!(dx, component::MixtureVolume, view, point, mode)
    air = component.air
    base = component.base
    p = state(point, view, 1)
    T = state(point, view, 2)
    x = volume_fractions(point, view)
    source_energy, source_vapor, source_trace, source_droplets = volume_source_inflow(component, view, point)
    # 물방울 원천은 질량 합에 넣지 않는다.
    mass = source_vapor + source_trace
    energy = source_energy + point.z[mixture_heat_column(component, view)]
    vapor = source_vapor
    trace = source_trace
    droplets = source_droplets
    width = port_internal_count(base)
    for k in 1:mixture_port_count(base)
        first = width * (k - 1)
        mass += point.z[view.internals[first + 1]]
        energy += point.z[view.internals[first + 2]]
        vapor += point.z[view.internals[first + 3]]
        trace += point.z[view.internals[first + 4]]
        droplets += point.z[view.internals[first + 5]]
    end

    volume_m3, volume_rate_m3_s = volume_size(base, view, point)
    condensation, evaporation = mixture_phase_change(component, volume_m3, p, T, x)
    wall_condensation, wall_energy = volume_wall_condensation(component, view, point)
    entrained = entrained_share(component)
    removed = condensation + wall_condensation
    energy -= (1 - entrained) * (condensation * condensed_water_enthalpy(air, T) + wall_energy)
    rates = mixture_volume_rates(air, volume_m3, volume_rate_m3_s, p, T, x, mass - removed + evaporation, energy,
        vapor - removed + evaporation, trace, droplets + entrained * removed - evaporation)
    for j in 1:3
        dx[view.states[j]] = rates[j]
    end
    dx[view.states[4]] = air.tracks_trace_gas ? rates[4] : zero(rates[4])
    dx[view.states[5]] = air.tracks_droplets ? rates[5] : zero(rates[5])
    if component_states(component) == 6
        dx[view.states[6]] = across(point, view, 6) - across(point, view, 7)
    end
    return nothing
end

"""
    mixture_volume_outputs(air, removed_kg_s, p, T, x)

체적 부품의 출력 10개: (1) 빠져나가는 응결수 W [kg/s], (2~10) F = [p, T, RH, x_w, y_w, HR, x_g, y_g, r_d].
"""
function mixture_volume_outputs(air::MoistAirMixtureProperties, removed_kg_s, p, T, x::MixtureFractions)
    y_w, y_g = mixture_mole_fractions(air, x)
    return (removed_kg_s, p, T, y_w * saturation_pressure_ratio(air.moist_air, p, T), x[1], y_w,
        moist_air_humidity_ratio(x), x[2], y_g, x[3])
end

# 출력 2번부터는 상태의 값이다. 1번 (응결수)만 유량에 달린다.
state_output_range(component::MixtureVolume) = 2:component_outputs(component)

function state_component_outputs!(y, component::MixtureVolume, view, point, mode)
    values = mixture_volume_outputs(component.air, 0.0, state(point, view, 1), state(point, view, 2),
        volume_fractions(point, view))
    for k in state_output_range(component)
        y[view.outputs[k]] = values[k]
    end
    return nothing
end

function component_outputs!(y, component::MixtureVolume, view, point, mode)
    p = state(point, view, 1)
    T = state(point, view, 2)
    x = volume_fractions(point, view)
    volume_m3, _ = volume_size(component.base, view, point)
    condensation, _ = mixture_phase_change(component, volume_m3, p, T, x)
    wall_condensation, _ = volume_wall_condensation(component, view, point)
    removed = (1 - entrained_share(component)) * (condensation + wall_condensation)
    values = mixture_volume_outputs(component.air, removed, p, T, x)
    for k in eachindex(values)
        y[view.outputs[k]] = values[k]
    end
    return nothing
end
