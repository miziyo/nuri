# 혼합 습공기의 저장조, 막음, 무한 저항, 유동 저항, 국부 조임, 수분 분리기.

mixture_defaults(::Type{ReservoirMA}) = (; trace_gas_spec=:mass_fraction, trace_gas_value=0.001,
    trace_gas_input=false, droplet_ratio=0.0, droplet_input=false)

function checked_mixture_settings(::Type{ReservoirMA}, settings)
    return (; trace_gas_spec=liquid_choice(settings.trace_gas_spec, :trace_gas_spec, TRACE_GAS_SPECS),
        trace_gas_value=mixture_share(settings.trace_gas_value, :trace_gas_value),
        trace_gas_input=liquid_flag(settings.trace_gas_input, :trace_gas_input),
        droplet_ratio=mixture_nonnegative(settings.droplet_ratio, :droplet_ratio),
        droplet_input=liquid_flag(settings.droplet_input, :droplet_input))
end

"""
    mixture_reservoir_state(component, view, point) -> (p_I [Pa], T_I [K], (x_w, x_g, r_d))

저장조 상태다. 입력 순서는 (압력, 온도, 습도, 미량 기체, 물방울) 가운데 켠 것이다. 압력과 온도는 물성 범위로 자른다.
"""
function mixture_reservoir_state(component::MixtureComponent{ReservoirMA}, view, point)
    base = component.base
    air = component.air
    settings = component.settings
    pressure_Pa, temperature_K, _ = reservoir_ma_state(base, view, point)
    next_input = component_inputs(base)
    humidity = base.humidity_input ? input(point, view, next_input) : base.humidity_value
    trace_gas = settings.trace_gas_value
    if settings.trace_gas_input
        next_input += 1
        trace_gas = input(point, view, next_input)
    end
    droplets = settings.droplet_input ? input(point, view, next_input + 1) : settings.droplet_ratio
    x_w, x_g = mixture_mass_fractions(air, pressure_Pa, temperature_K, base.humidity_spec, humidity,
        settings.trace_gas_spec, trace_gas; saturation_humidity=base.saturation_humidity)
    return pressure_Pa, temperature_K, (x_w, x_g, air.tracks_droplets ? max(droplets, 0.0) : 0.0)
end

port_domains(::MixtureComponent{ReservoirMA}) = MIXTURE_PORT
port_node_suffixes(::MixtureComponent{ReservoirMA}) = MIXTURE_PORT_SUFFIXES
component_internals(::MixtureComponent{ReservoirMA}) = 5
component_inputs(component::MixtureComponent{ReservoirMA}) = component_inputs(component.base) +
    Int(component.settings.trace_gas_input) + Int(component.settings.droplet_input)
initial_internals(::MixtureComponent{ReservoirMA}) = zeros(5)

function limit_newton_step!(::MixtureComponent{ReservoirMA}, view, p, step)
    clip_mixture_port_steps!(step, view, 1)
    return nothing
end

function evaluate!(residual, jacobian, component::MixtureComponent{ReservoirMA}, view, point, mode)
    air = component.air
    area_m2 = component.base.area_m2
    pressure_Pa, temperature_K, fractions = mixture_reservoir_state(component, view, point)
    columns = gas_local_columns(view, Val(5), Val(5))
    variables = seed_duals(gas_local_values(point, view, Val(5), Val(5)))
    add_mixture_port_flows!(residual, jacobian, view, point, 1, ntuple(j -> view.internals[j], Val(5)), 1.0)
    flows = ntuple(j -> variables[5 + j], Val(5))
    # p_A − p_I = 0과 포트 대류. 저장조의 전엔탈피는 포트 유량의 운동 에너지 항을 더한다.
    inner_total_enthalpy = moist_air_inner_total_enthalpy(air, pressure_Pa, temperature_K, fractions, flows[1], area_m2)
    convection = mixture_port_convection(air, area_m2, variables[1], variables[2],
        (variables[3], variables[4], variables[5]), flows, inner_total_enthalpy, outflow_fractions(fractions))
    stamp_dual_rows!(residual, jacobian, view.internals, columns, (variables[1] - pressure_Pa, convection...))
    return nothing
end

port_domains(::MixtureComponent{CapMA}) = MIXTURE_PORT
port_node_suffixes(::MixtureComponent{CapMA}) = MIXTURE_PORT_SUFFIXES
evaluate!(residual, jacobian, ::MixtureComponent{CapMA}, view, point, mode) = nothing

const MixtureTwoPort = Union{MixtureComponent{InfiniteFlowResistanceMA}, MixtureComponent{FlowResistanceMA},
    MixtureComponent{LocalRestrictionMA}, MixtureComponent{MoistureSeparatorMA}, MixtureComponent{PressureSourceMA},
    MixtureComponent{FlowRateSourceMA}, MixtureComponent{FlowRateSensorMA}}

port_domains(::MixtureTwoPort) = (MIXTURE_PORT..., MIXTURE_PORT...)
port_node_suffixes(::MixtureTwoPort) = (MIXTURE_PORT_SUFFIXES..., MIXTURE_PORT_SUFFIXES...)

evaluate!(residual, jacobian, ::MixtureComponent{InfiniteFlowResistanceMA}, view, point, mode) = nothing

component_internals(::MixtureComponent{FlowResistanceMA}) = 9
initial_internals(component::MixtureComponent{FlowResistanceMA}) = mixture_two_port_start(component.air)

function limit_newton_step!(component::MixtureComponent{FlowResistanceMA}, view, p, step)
    clip_mixture_port_steps!(step, view, 2)
    clip_mixture_inner_steps!(step, component.air, view, 6)
    return nothing
end

function evaluate!(residual, jacobian, component::MixtureComponent{FlowResistanceMA}, view, point, mode)
    air = component.air
    add_mixture_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(10), Val(9))
    z = seed_duals(gas_local_values(point, view, Val(10), Val(9)))
    flow_equation = z[11] - moist_air_resistance_flow(component.base, air, z[1], z[2], (z[3], z[4], z[5]), z[6], z[7],
        (z[8], z[9], z[10]))
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, mixture_two_port_convection(air, component.base.area_m2, z)...))
    return nothing
end

# 국부 조임. 내부 미지수: 두 포트 공통 9개, (10) p_R, (11) T_R, (12) T_A, (13) T_B.
component_internals(::MixtureComponent{LocalRestrictionMA}) = 13
component_inputs(component::MixtureComponent{LocalRestrictionMA}) = component_inputs(component.base)

function initial_internals(component::MixtureComponent{LocalRestrictionMA})
    air = component.air
    temperature_K = air.atmospheric_temperature_K
    return [mixture_two_port_start(air); air.atmospheric_pressure_Pa; temperature_K; temperature_K; temperature_K]
end

# 두 포트의 시작 압력이 두 배 넘게 다르면 (예: 고압 탱크의 감압 밸브) 거의 닫힌 채 막힌 유동에서 시작한다.
# 유량 0과 1기압에서 시작하면 Newton의 첫 걸음에서 유량의 방향이 뒤집히고 압력이 음수로 간다.
const CHOKED_START_PRESSURE_RATIO = 0.55
const CHOKED_START_AREA_SHARE = 1e-4

function refine_starts!(z, component::MixtureComponent{LocalRestrictionMA}, view, point, mode)
    base = component.base
    pressures = (across(point, view, 1), across(point, view, 6))
    high, low = maximum(pressures), minimum(pressures)
    if low <= 0 || high < 2 * low
        return nothing
    end
    upstream = pressures[1] == high ? 1 : 2
    temperature_K = across(point, view, mixture_port(upstream, 2))
    fractions = node_fractions(point, view, upstream)
    area_m2 = base.variable_area ? restriction_start_area(base) : base.restriction_area_m2
    # 막힌 유동의 어림: ṁ = C_d S p √(γ/(R T)) (2/(γ + 1))^((γ + 1)/(2 (γ − 1))), γ = 1.4.
    flow_kg_s = 0.58 * base.discharge_coefficient * area_m2 * high *
        sqrt(1.4 / (moist_air_gas_constant(component.air, fractions) * temperature_K))
    starts = zeros(component_internals(component))
    starts[1] = upstream == 1 ? flow_kg_s : -flow_kg_s
    # 부품 안의 전엔탈피, 조성, 온도는 고압 쪽 포트의 값에서 시작한다.
    starts[6] = moist_air_enthalpy(component.air, temperature_K, fractions)
    starts[7:9] .= fractions
    starts[10] = CHOKED_START_PRESSURE_RATIO * high
    starts[11:13] .= temperature_K
    z[view.internals] .= solve_internal_starts(component, [across(point, view, port) for port in 1:10], starts, [area_m2])
    return nothing
end

restriction_start_area(base) = max(base.minimum_area_m2, CHOKED_START_AREA_SHARE * base.maximum_area_m2)

# 포트의 값과 입력을 고정하고 부품의 내부 식만 Newton으로 푼 내부 미지수. 수렴하지 않으면 starts를 그대로 돌려준다.
function solve_internal_starts(component, port_values, starts, inputs)
    ports = length(port_values)
    unknowns = ports + length(starts)
    rows = ports+1:unknowns
    view = LocalView(collect(1:ports), rows, 1:0, eachindex(inputs), 1:0, 1:0)
    z = [port_values; starts]
    point = NetworkPoint(z, Float64[], inputs, 0.0)
    residual, jacobian, step = zeros(unknowns), zeros(unknowns, unknowns), zeros(unknowns)
    for _ in 1:50
        fill!(residual, 0.0)
        fill!(jacobian, 0.0)
        evaluate!(residual, jacobian, component, view, point, 0)
        if !all(isfinite, residual) || !all(isfinite, jacobian)
            return starts
        end
        factorization = NuriCore.LUFactorization(jacobian[rows, rows], zeros(Int, length(starts)))
        if !NuriCore.try_factorize_lu!(factorization.coefficients, factorization.permutation, Val(false))
            return starts
        end
        step[rows] .= NuriCore.lu_solve(factorization, residual[rows])
        limit_newton_step!(component, view, point, step)
        scale = newton_step_scale(component, view, point, step)
        z .-= scale .* step
        if scale == 1.0 && all(k -> abs(step[k]) <= 1e-9 * max(1e-6, abs(z[k])), rows)
            return z[rows]
        end
    end
    return starts
end

function limit_newton_step!(component::MixtureComponent{LocalRestrictionMA}, view, p, step)
    clip_mixture_port_steps!(step, view, 2)
    clip_mixture_inner_steps!(step, component.air, view, 6)
    for k in 11:13
        clip_newton_step!(step, view.internals[k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

# 조임의 규칙에 더해 두 포트의 압력도 한 걸음에 80 %까지만 줄인다.
function newton_step_scale(component::MixtureComponent{LocalRestrictionMA}, view, p, step)
    scale = restriction_step_scale(component.base, component.air, view, p, step,
        (internal(p, view, 7), internal(p, view, 8), internal(p, view, 9)), 10, 11)
    for k in 1:2
        node = port_node(view, mixture_port(k, 1))
        if node != 0 && p.z[node] > 0 && scale * step[node] > 0.8 * p.z[node]
            scale = 0.8 * p.z[node] / step[node]
        end
    end
    return scale
end

function evaluate!(residual, jacobian, component::MixtureComponent{LocalRestrictionMA}, view, point, mode)
    air = component.air
    base = component.base
    add_mixture_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(10), Val(13))
    z = seed_duals(gas_local_values(point, view, Val(10), Val(13)))
    flow_equation, restriction_equations... = moist_air_restriction_equations(base, air,
        restriction_area(base, view, point), z[1], z[6], z[11], z[16], (z[17], z[18], z[19]), z[20], z[21], z[22],
        z[23])
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, mixture_two_port_convection(air, base.area_m2, z)..., restriction_equations...))
    return nothing
end

# 수분 분리기. 내부 미지수: (1~5) A 유량, (6~10) B 유량, (11) ht_I, (12~14) 부품 안의 조성.
mixture_defaults(::Type{MoistureSeparatorMA}) = (; fraction_droplets_removed=0.5)
checked_mixture_settings(::Type{MoistureSeparatorMA}, settings) =
    (; fraction_droplets_removed=mixture_share(settings.fraction_droplets_removed, :fraction_droplets_removed))

component_internals(::MixtureComponent{MoistureSeparatorMA}) = 14
component_outputs(::MixtureComponent{MoistureSeparatorMA}) = 2
initial_internals(component::MixtureComponent{MoistureSeparatorMA}) =
    [zeros(5); mixture_two_port_start(component.air)]

function limit_newton_step!(component::MixtureComponent{MoistureSeparatorMA}, view, p, step)
    clip_mixture_port_steps!(step, view, 2)
    clip_mixture_inner_steps!(step, component.air, view, 11)
    return nothing
end

"""
    mixture_separator_removal(component, z) -> (ṁ_w,rem, ṁ_d,rem [kg/s], Φ_rem [W])

분리기가 빼는 수증기, 물방울, 에너지다. 물방울도 수증기와 같은 매끈한 방향 전환 (tanh)을 쓰고
ṁ_d,rem = f_d ṁ r_d, 그 엔탈피는 h_d다. z는 (A 절점 5개, B 절점 5개, A 유량 5개, B 유량 5개, …) 순서다.
"""
@inline function mixture_separator_removal(component::MixtureComponent{MoistureSeparatorMA}, z)
    base = component.base
    vapor, vapor_energy = moisture_separator_removal(base,
        (z[1], z[2], z[3], z[6], z[7], z[8], z[11], z[16]))
    average_flow = (z[11] - z[16]) / 2
    if !component.air.tracks_droplets || average_flow == 0
        return vapor, zero(vapor), vapor_energy
    end
    transition = tanh(3 * average_flow / base.laminar_mass_flow_kg_s)
    fraction = component.settings.fraction_droplets_removed
    if average_flow > 0
        droplets = fraction * z[11] * transition * z[5]
        enthalpy = condensed_water_enthalpy(component.air, z[2])
    else
        droplets = -fraction * z[16] * transition * z[10]
        enthalpy = condensed_water_enthalpy(component.air, z[7])
    end
    return vapor, droplets, vapor_energy + droplets * enthalpy
end

function evaluate!(residual, jacobian, component::MixtureComponent{MoistureSeparatorMA}, view, point, mode)
    air = component.air
    base = component.base
    internals = view.internals
    add_mixture_port_flows!(residual, jacobian, view, point, 1, ntuple(j -> internals[j], Val(5)), 1.0)
    add_mixture_port_flows!(residual, jacobian, view, point, 2, ntuple(j -> internals[5 + j], Val(5)), 1.0)
    columns = gas_local_columns(view, Val(10), Val(14))
    z = seed_duals(gas_local_values(point, view, Val(10), Val(14)))
    at_a = (z[3], z[4], z[5])
    at_b = (z[8], z[9], z[10])
    flow_equation = z[11] - moist_air_resistance_flow(base, air, z[1], z[2], at_a, z[6], z[7], at_b)
    vapor, droplets, energy = mixture_separator_removal(component, z)
    # 균형: 질량, 에너지, 수증기, 미량 기체, 물방울. 질량 유량은 물방울을 세지 않는다.
    balances = (z[11] + z[16] - vapor, z[12] + z[17] - energy, z[13] + z[18] - vapor, z[14] + z[19],
        z[15] + z[20] - droplets)
    inner_fractions = (z[22], z[23], z[24])
    convection_a = mixture_port_convection(air, base.area_m2, z[1], z[2], at_a, ntuple(j -> z[10 + j], Val(5)), z[21],
        inner_fractions)
    convection_b = mixture_port_convection(air, base.area_m2, z[6], z[7], at_b, ntuple(j -> z[15 + j], Val(5)), z[21],
        inner_fractions)
    stamp_dual_rows!(residual, jacobian, internals, columns,
        (flow_equation, balances..., convection_a..., convection_b...))
    return nothing
end

function component_outputs!(y, component::MixtureComponent{MoistureSeparatorMA}, view, point, mode)
    vapor, droplets, _ = mixture_separator_removal(component, gas_local_values(point, view, Val(10), Val(14)))
    y[view.outputs[1]] = vapor
    y[view.outputs[2]] = droplets
    return nothing
end
