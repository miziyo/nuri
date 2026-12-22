# 508a 열교환기. 두 유로와 열전달식을 하나의 회로망 부품으로 합친다.
struct FlowHeatExchanger{A,B,H} <: Component
    first::A
    second::B
    transfer::H
end

"""
    HeatExchangerG(; side_1=(), transfer=(), model=:standard)

기체 열교환기다. A1, B1과 제어 유체 입구의 열 포트 H2를 연결한다. 입력은 열용량 유량 [W/K]과 열전달계수 [W/(m² K)]다.
유용도와 열용량 유량으로 Q = ε Cmin ΔT를 계산한다. 출력은 첫 유로에 들어가는 열유량 [W]이다.
"""
const HeatExchangerG = FlowHeatExchanger{HeatExchangerInterfaceG,Nothing,EffectivenessNTUHeatTransfer}

"""
    HeatExchangerTL(; side_1=(), transfer=(), model=:standard)

열액체 열교환기다. A1, B1과 제어 유체 입구의 열 포트 H2를 연결한다. 입력은 열용량 유량 [W/K]과 열전달계수 [W/(m² K)]다.
유용도와 열용량 유량으로 Q = ε Cmin ΔT를 계산한다. 출력은 첫 유로에 들어가는 열유량 [W]이다.
"""
const HeatExchangerTL = FlowHeatExchanger{HeatExchangerInterfaceTL,Nothing,EffectivenessNTUHeatTransfer}

"""
    HeatExchangerGG(; side_1=(), side_2=(), transfer=(), model=:standard)

기체·기체 열교환기다. A1, B1, A2, B2 순으로 연결한다.
유용도와 열용량 유량으로 Q = ε Cmin ΔT를 계산한다. 출력은 각 유로에 들어가는 열유량 [W]이다.
"""
const HeatExchangerGG = FlowHeatExchanger{HeatExchangerInterfaceG,HeatExchangerInterfaceG,EffectivenessNTUHeatTransfer}

"""
    HeatExchangerGTL(; side_1=(), side_2=(), transfer=(), model=:standard)

기체·열액체 열교환기다. A1, B1, A2, B2 순으로 연결한다.
유용도와 열용량 유량으로 Q = ε Cmin ΔT를 계산한다. 출력은 각 유로에 들어가는 열유량 [W]이다.
"""
const HeatExchangerGTL = FlowHeatExchanger{HeatExchangerInterfaceG,HeatExchangerInterfaceTL,EffectivenessNTUHeatTransfer}

"""
    HeatExchangerTLTL(; side_1=(), side_2=(), transfer=(), model=:standard)

열액체·열액체 열교환기다. A1, B1, A2, B2 순으로 연결한다.
유용도와 열용량 유량으로 Q = ε Cmin ΔT를 계산한다. 출력은 각 유로에 들어가는 열유량 [W]이다.
"""
const HeatExchangerTLTL = FlowHeatExchanger{HeatExchangerInterfaceTL,HeatExchangerInterfaceTL,EffectivenessNTUHeatTransfer}

"""
    SpecificDissipationHeatExchangerG(; side_1=(), transfer=(), model=:standard)

기체 열교환기다. A1, B1과 제어 유체 입구의 열 포트 H2를 연결한다. 입력은 비열 [J/(kg K)]과 유량 [kg/s]다.
비방열량 표로 Q = SD ΔT를 계산한다. 출력은 첫 유로에 들어가는 열유량 [W]이다.
"""
const SpecificDissipationHeatExchangerG = FlowHeatExchanger{SpecificDissipationHeatExchangerInterfaceG,Nothing,SpecificDissipationHeatTransfer}

"""
    SpecificDissipationHeatExchangerTL(; side_1=(), transfer=(), model=:standard)

열액체 열교환기다. A1, B1과 제어 유체 입구의 열 포트 H2를 연결한다. 입력은 비열 [J/(kg K)]과 유량 [kg/s]다.
비방열량 표로 Q = SD ΔT를 계산한다. 출력은 첫 유로에 들어가는 열유량 [W]이다.
"""
const SpecificDissipationHeatExchangerTL = FlowHeatExchanger{SpecificDissipationHeatExchangerInterfaceTL,Nothing,SpecificDissipationHeatTransfer}

"""
    SpecificDissipationHeatExchangerGG(; side_1=(), side_2=(), transfer=(), model=:standard)

기체·기체 열교환기다. A1, B1, A2, B2 순으로 연결한다.
비방열량 표로 Q = SD ΔT를 계산한다. 출력은 각 유로에 들어가는 열유량 [W]이다.
"""
const SpecificDissipationHeatExchangerGG = FlowHeatExchanger{SpecificDissipationHeatExchangerInterfaceG,SpecificDissipationHeatExchangerInterfaceG,SpecificDissipationHeatTransfer}

"""
    SpecificDissipationHeatExchangerGTL(; side_1=(), side_2=(), transfer=(), model=:standard)

기체·열액체 열교환기다. A1, B1, A2, B2 순으로 연결한다.
비방열량 표로 Q = SD ΔT를 계산한다. 출력은 각 유로에 들어가는 열유량 [W]이다.
"""
const SpecificDissipationHeatExchangerGTL = FlowHeatExchanger{SpecificDissipationHeatExchangerInterfaceG,SpecificDissipationHeatExchangerInterfaceTL,SpecificDissipationHeatTransfer}

"""
    SpecificDissipationHeatExchangerTLTL(; side_1=(), side_2=(), transfer=(), model=:standard)

열액체·열액체 열교환기다. A1, B1, A2, B2 순으로 연결한다.
비방열량 표로 Q = SD ΔT를 계산한다. 출력은 각 유로에 들어가는 열유량 [W]이다.
"""
const SpecificDissipationHeatExchangerTLTL = FlowHeatExchanger{SpecificDissipationHeatExchangerInterfaceTL,SpecificDissipationHeatExchangerInterfaceTL,SpecificDissipationHeatTransfer}

# TOML에서는 하위 표, Julia에서는 같은 키의 이름 있는 튜플을 받는다.
function exchanger_options(options, name)
    if isempty(options)
        return NamedTuple()
    end
    if !isa(options, NamedTuple) && !isa(options, AbstractDict)
        throw(ArgumentError("$name must be a table of component options"))
    end
    entries = Pair{Symbol,Any}[]
    for (key, value) in pairs(options)
        field = Symbol(key)
        if field in (:pressure_loss, :heat_transfer, :arrangement, :cross_flow, :capacity_check) && value isa String
            value = Symbol(value)
        end
        push!(entries, field => value)
    end
    return (; entries...)
end

function exchanger_wall(::Type{EffectivenessNTUHeatTransfer}, first, second, options, model)
    # 같은 면의 열전달 면적은 한 번만 지정한다.
    settings = (; options...)
    for (channel, key) in ((first, :area_1_m2), (second, :area_2_m2))
        if haskey(channel, :heat_area_m2) && haskey(settings, key) && channel.heat_area_m2 != settings[key]
            throw(ArgumentError("inconsistent heat transfer area between channel and wall"))
        end
    end
    area_1 = get(first, :heat_area_m2, get(settings, :area_1_m2, 0.4))
    area_2 = get(second, :heat_area_m2, get(settings, :area_2_m2, 0.4))
    return EffectivenessNTUHeatTransfer(; settings..., area_1_m2=area_1, area_2_m2=area_2, model)
end

function FlowHeatExchanger{A,B,H}(; side_1=(), side_2=(), transfer=(), model=:standard) where {A,B,H}
    first = exchanger_options(side_1, :side_1)
    second = exchanger_options(side_2, :side_2)
    options = exchanger_options(transfer, :transfer)
    if B === Nothing && !isempty(second)
        throw(ArgumentError("a controlled second fluid has no flow channel"))
    end
    if haskey(options, :model)
        throw(ArgumentError("specify the heat transfer model at the exchanger level"))
    end
    if H === EffectivenessNTUHeatTransfer
        wall = exchanger_wall(H, first, second, options, model)
        first = (; first..., heat_area_m2=wall.area_m2[1])
        if B !== Nothing
            second = (; second..., heat_area_m2=wall.area_m2[2])
        end
    end
    a = A(; first...)
    b = B === Nothing ? nothing : B(; second...)
    if H === SpecificDissipationHeatTransfer
        # R2026a의 비방열량 용량 제한에는 두 유로 중 작은 영유량 문턱을 공통으로 쓴다.
        threshold = isnothing(b) ? a.threshold_kg_s : min(a.threshold_kg_s, b.threshold_kg_s)
        wall = SpecificDissipationHeatTransfer(; threshold_kg_s=threshold, options..., model)
    end
    return FlowHeatExchanger{A,B,H}(a, b, wall)
end

function with_domain_parameters(c::FlowHeatExchanger, ports)
    first = with_domain_parameters(c.first, ports)
    second = isnothing(c.second) ? nothing : with_domain_parameters(c.second, ports[5:end])
    return typeof(c)(first, second, c.transfer)
end

function exchanger_ports(c, select)
    left = select(c.first)
    if isnothing(c.second)
        return left
    end
    return (left[1:4]..., select(c.second)[1:4]...)
end

port_domains(c::FlowHeatExchanger) = exchanger_ports(c, port_domains)
port_node_suffixes(c::FlowHeatExchanger) = exchanger_ports(c, port_node_suffixes)
component_inputs(c::FlowHeatExchanger) = isnothing(c.second) ? 2 : 0
component_outputs(c::FlowHeatExchanger) = isnothing(c.second) ? 1 : 2
is_linear(::FlowHeatExchanger) = false
has_state_dependent_coefficients(::FlowHeatExchanger) = true

@inline function exchanger_channels(c)
    return isnothing(c.second) ? (c.first,) : (c.first, c.second)
end

function component_states(c::FlowHeatExchanger)
    return sum(component_states, exchanger_channels(c)) + component_states(c.transfer)
end

function component_internals(c::FlowHeatExchanger)
    # 각 유로의 입구 온도 H는 내부 대수 미지수 한 개다.
    return sum(component_internals, exchanger_channels(c)) + component_outputs(c)
end

function initial_states(c::FlowHeatExchanger)
    values = initial_states(c.first)
    if !isnothing(c.second)
        append!(values, initial_states(c.second))
    end
    if component_states(c.transfer) > 0
        append!(values, initial_states(c.transfer))
    end
    return values
end

function initial_internals(c::FlowHeatExchanger)
    values = Float64[]
    for channel in exchanger_channels(c)
        append!(values, initial_internals(channel))
        push!(values, channel.initial_temperature_K)
    end
    return values
end

# 내부 유로마다 고유한 상태와 대수 미지수를 배정한다. 외부에서 보이는 포트는 네 위치량씩이다.
@inline function exchanger_view(c, view, index)
    channel = index == 1 ? c.first : c.second
    start = first(view.internals) + (index - 1) * (component_internals(c.first) + 1)
    temperature_node = start + component_internals(channel)
    ports = 4 * (index - 1)
    nodes = [port_node(view, ports+1), port_node(view, ports+2), port_node(view, ports+3),
        port_node(view, ports+4), temperature_node]
    first_state = first(view.states) + (index - 1) * component_states(c.first)
    states = first_state:(first_state + component_states(channel) - 1)
    return LocalView(nodes, start:(temperature_node-1), states, 1:0, 1:2, 1:0)
end

function limit_newton_step!(c::FlowHeatExchanger, view, point, step)
    for (i, channel) in enumerate(exchanger_channels(c))
        limit_newton_step!(channel, exchanger_view(c, view, i), point, step)
    end
    return nothing
end

# 이중수 입력으로 ε-NTU와 비방열량 표를 계산할 때 필요한 국소 미분.
Base.expm1(x::LocalDual) = chain(x, expm1(x.value), exp(x.value))
Base.log1p(x::LocalDual) = chain(x, log1p(x.value), 1 / (1 + x.value))
Base.cbrt(x::LocalDual) = chain(x, cbrt(x.value), 1 / (3 * cbrt(x.value)^2))
function Base.hypot(x::LocalDual, y::Real)
    size = hypot(x.value, y)
    return chain(x, size, size > 0 ? x.value / size : 0.0)
end
Base.hypot(x::Real, y::LocalDual) = hypot(y, x)
function Base.hypot(x::LocalDual{N}, y::LocalDual{N}) where {N}
    size = hypot(x.value, y.value)
    if size == 0
        return zero(x)
    end
    return LocalDual{N}(size, combine_partials(x.value / size, x.partials, y.value / size, y.partials))
end

@inline function channel_average(lookup, fluid, temperature::LocalDual, pressure::LocalDual, ta, tb, weight)
    inside = tl_valid_property_dual(lookup, fluid, pressure, temperature)
    left = tl_valid_property_dual(lookup, fluid, pressure, ta)
    right = tl_valid_property_dual(lookup, fluid, pressure, tb)
    return (inside + weight * left + (1-weight) * right) / 2
end

@inline function exchanger_signals(channel, view, point, variables)
    pa, ta, pb, tb, ma, mb = variables
    pressure = channel.dynamic ? state(point, view, 1) + zero(pa) : (pa + pb) / 2
    temperature = state(point, view, component_states(channel)) + zero(pa)
    mass = (ma - mb) / 2
    cp, viscosity, conductivity, prandtl = channel_transport(channel.fluid, temperature, pressure,
        ta, tb, channel_weight(channel, mass))
    if channel.law isa FilmChannel
        coefficient = channel_film(channel.law, mass / channel.area_m2, viscosity, conductivity, prandtl)
        return mass * cp, coefficient
    end
    return cp, mass
end

@inline function exchanger_rate(wall::EffectivenessNTUHeatTransfer, inputs)
    rates = heat_transfer_point(wall, inputs...)
    return rates.transfer, rates.films
end

@inline function exchanger_rate(wall::SpecificDissipationHeatTransfer, inputs)
    # 초기 Newton 시도에서 유량은 0일 수 있다. 용량 초과 진단은 수렴한 출력에서 검사한다.
    limited = SpecificDissipationHeatTransfer(wall.table, wall.threshold_kg_s, false)
    return specific_dissipation(limited, inputs...), nothing
end

@inline function exchanger_columns(view)
    return (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4),
        view.internals[1], view.internals[2])
end

@inline function exchanger_variables(view, point)
    return (across(point, view, 1), across(point, view, 2), across(point, view, 3), across(point, view, 4),
        internal(point, view, 1), internal(point, view, 2))
end

@inline function add_exchanger_power!(residual, jacobian, row, columns, power)
    if row != 0
        residual[row] += power.value
        for j in eachindex(columns)
            add_jacobian!(jacobian, row, columns[j], power.partials[j])
        end
    end
    return nothing
end

@inline function exchanger_balance!(residual, jacobian, c, view, point, left, right, columns, signals)
    t1 = across(point, left, 5)
    t2 = across(point, right, 5)
    node_1 = port_node(left, 5)
    node_2 = port_node(right, 5)
    # 각 열 포트의 합은 0이다. 열용량 유량과 막 계수도 압력·온도·유량의 함수다.
    transfer, films = exchanger_rate(c.transfer, signals)
    if component_states(c.transfer) > 0
        wall = last(view.states)
        one = films[1] + zero(signals[1])
        two = films[2] + zero(signals[1])
        power_1 = one * (t1 - point.x[wall-1])
        power_2 = two * (t2 - point.x[wall])
        add_jacobian!(jacobian, node_1, node_1, one.value)
        add_jacobian!(jacobian, node_2, node_2, two.value)
    else
        rate = transfer + zero(signals[1])
        power_1 = rate * (t1 - t2)
        power_2 = -power_1
        add_jacobian!(jacobian, node_1, node_1, rate.value)
        add_jacobian!(jacobian, node_1, node_2, -rate.value)
        add_jacobian!(jacobian, node_2, node_1, -rate.value)
        add_jacobian!(jacobian, node_2, node_2, rate.value)
    end
    add_exchanger_power!(residual, jacobian, node_1, columns, power_1)
    add_exchanger_power!(residual, jacobian, node_2, columns, power_2)
    return nothing
end

function evaluate!(residual, jacobian, c::FlowHeatExchanger, view, point, mode)
    left = exchanger_view(c, view, 1)
    evaluate!(residual, jacobian, c.first, left, point, mode)
    if isnothing(c.second)
        columns = exchanger_columns(left)
        variables = seed_duals(exchanger_variables(left, point))
        one = exchanger_signals(c.first, left, point, variables)
        two = (input(point, view, 1), input(point, view, 2))
        right = view
    else
        right = exchanger_view(c, view, 2)
        evaluate!(residual, jacobian, c.second, right, point, mode)
        columns = (exchanger_columns(left)..., exchanger_columns(right)...)
        variables = seed_duals((exchanger_variables(left, point)..., exchanger_variables(right, point)...))
        one = exchanger_signals(c.first, left, point, variables[1:6])
        two = exchanger_signals(c.second, right, point, variables[7:12])
    end
    return exchanger_balance!(residual, jacobian, c, view, point, left, right, columns, (one..., two...))
end

function exchanger_operating_point(c, view, point)
    left = exchanger_view(c, view, 1)
    one = exchanger_signals(c.first, left, point, exchanger_variables(left, point))
    if isnothing(c.second)
        two = (input(point, view, 1), input(point, view, 2))
        right = view
    else
        right = exchanger_view(c, view, 2)
        two = exchanger_signals(c.second, right, point, exchanger_variables(right, point))
    end
    return (across(point, left, 5), across(point, right, 5), one..., two...)
end

function state_derivatives!(dx, c::FlowHeatExchanger, view, point, mode)
    for (i, channel) in enumerate(exchanger_channels(c))
        state_derivatives!(dx, channel, exchanger_view(c, view, i), point, mode)
    end
    if component_states(c.transfer) > 0
        operating = exchanger_operating_point(c, view, point)
        t1, t2 = operating[1], operating[2]
        rates = heat_transfer_point(c.transfer, operating[3:6]...)
        power = rates.transfer * (t1 - t2)
        wall = last(view.states)
        capacity = c.transfer.half_capacity_J_K
        dx[wall-1] = (rates.films[1] * (t1 - point.x[wall-1]) - power) / capacity
        dx[wall] = (rates.films[2] * (t2 - point.x[wall]) + power) / capacity
    end
    return nothing
end

function component_outputs!(outputs, c::FlowHeatExchanger, view, point, mode)
    # 두 유체 사이의 열유량 부호는 유로 안으로 들어올 때 양이다.
    for (i, channel) in enumerate(exchanger_channels(c))
        local_view = exchanger_view(c, view, i)
        pressure = channel.dynamic ? state(point, local_view, 1) :
            (across(point, local_view, 1) + across(point, local_view, 3)) / 2
        temperature = state(point, local_view, component_states(channel))
        fluid = channel.fluid
        if !isfinite(temperature) || temperature < fluid.minimum_temperature_K || temperature > fluid.maximum_temperature_K
            throw(DomainError(temperature, "exchanger channel temperature outside fluid range"))
        end
        if !isfinite(pressure) || pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
            throw(DomainError(pressure, "exchanger channel pressure outside fluid range"))
        end
        outputs[view.outputs[i]] = internal(point, local_view, 7)
    end
    if c.transfer isa SpecificDissipationHeatTransfer
        operating = exchanger_operating_point(c, view, point)
        specific_dissipation(c.transfer, operating[3:6]...)
    end
    return nothing
end

const CONTROLLED_EXCHANGER_KEYS = (side_1=:side_1, transfer=:transfer, model=:model)
const COUPLED_EXCHANGER_KEYS = (side_1=:side_1, side_2=:side_2, transfer=:transfer, model=:model)
register_network_component!("heat_exchanger_g", HeatExchangerG,
    CONTROLLED_EXCHANGER_KEYS; symbol_keywords=(:model,))
register_network_component!("heat_exchanger_tl", HeatExchangerTL,
    CONTROLLED_EXCHANGER_KEYS; symbol_keywords=(:model,))
register_network_component!("heat_exchanger_g_g", HeatExchangerGG,
    COUPLED_EXCHANGER_KEYS; symbol_keywords=(:model,))
register_network_component!("heat_exchanger_g_tl", HeatExchangerGTL,
    COUPLED_EXCHANGER_KEYS; symbol_keywords=(:model,))
register_network_component!("heat_exchanger_tl_tl", HeatExchangerTLTL,
    COUPLED_EXCHANGER_KEYS; symbol_keywords=(:model,))
register_network_component!("specific_dissipation_heat_exchanger_g", SpecificDissipationHeatExchangerG,
    CONTROLLED_EXCHANGER_KEYS; symbol_keywords=(:model,))
register_network_component!("specific_dissipation_heat_exchanger_tl", SpecificDissipationHeatExchangerTL,
    CONTROLLED_EXCHANGER_KEYS; symbol_keywords=(:model,))
register_network_component!("specific_dissipation_heat_exchanger_g_g", SpecificDissipationHeatExchangerGG,
    COUPLED_EXCHANGER_KEYS; symbol_keywords=(:model,))
register_network_component!("specific_dissipation_heat_exchanger_g_tl", SpecificDissipationHeatExchangerGTL,
    COUPLED_EXCHANGER_KEYS; symbol_keywords=(:model,))
register_network_component!("specific_dissipation_heat_exchanger_tl_tl", SpecificDissipationHeatExchangerTLTL,
    COUPLED_EXCHANGER_KEYS; symbol_keywords=(:model,))
