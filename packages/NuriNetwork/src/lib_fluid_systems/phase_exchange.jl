# 510a 두 유로를 각각 하나의 유한 체적으로 놓는 응축기·증발기.
# 초기 구역 체적 비율과 총 질량 증가량에 대한 로그 민감도 [kg⁻¹].
struct PlateZoneStorage
    liquid::Float64
    vapor::Float64
    liquid_per_kg::Float64
    vapor_per_kg::Float64
end

struct PhaseExchange{A,B,Style} <: Component
    first::A
    second::B
    resistance_K_W::Float64
    rated_W::Float64
    design_gap_K::Float64
    automatic_gap::Bool
    plate_count::Int
    mixed_storage::Union{Nothing,PlateZoneStorage}
end

"""
    SystemLevelHeatExchanger2P2P(; side_1=(), side_2=(), rated_W=100, ...)

2상 유체 두 유로의 정격 열교환기다. A1, B1, A2, B2 순서로 연결한다.
UA = Q정격/ΔT설계 [W/K]인 단일 체적 근사다. 온도차를 생략하면 두 초기 온도 차의 절댓값을 쓴다.
정격 열량 대신 첫 유로의 정격 질량 유량과 출구 엔탈피를 주면 Q정격 = ṁ |h입구 − h출구|다. 유로 마찰은 등가 관에서 계산한다.
출력은 각 유체가 받는 열 [W]이다. 이동 경계를 별도로 추적하지 않는다.
"""
const SystemLevelHeatExchanger2P2P = PhaseExchange{Pipe2P,Pipe2P,:rated}

"""
    CondenserEvaporator2PG(; side_1=(), side_2=(), fouling_m2K_W=1e-4, ...)

2상 유체와 기체 사이의 관형 응축기·증발기다. A1, B1, A2, B2 순서로 연결한다.
벽에 축열이 없고 Q₁ + Q₂ = 0, T벽₂ − T벽₁ = R Q₁이다. 각 유로의 전열과 압력 손실은 등가 관에서 구한다.
정체 부근의 기체 저장 질량은 m = pV/(R T평), T평 = T초 + (1/4)(T출 − T초)로 근사한다.
출력은 각 유체가 받는 열 [W]이다. 이동 경계를 별도로 추적하지 않는다.
"""
const CondenserEvaporator2PG = PhaseExchange{Pipe2P,PipeG,:tube}

"""
    SystemLevelCondenserEvaporator2PG(; side_1=(), side_2=(), rated_W=100, ...)

2상 유체와 기체 사이의 정격 응축기·증발기다. A1, B1, A2, B2 순서로 연결한다.
UA = Q정격/ΔT설계 [W/K]인 단일 체적 근사다. 온도차를 생략하면 두 초기 온도 차의 절댓값을 쓴다.
정격 열량 대신 첫 유로의 정격 질량 유량과 출구 엔탈피를 주면 Q정격 = ṁ |h입구 − h출구|다. 유로 마찰은 등가 관에서 계산한다.
출력은 각 유체가 받는 열 [W]이다. 이동 경계를 별도로 추적하지 않는다.
"""
const SystemLevelCondenserEvaporator2PG = PhaseExchange{Pipe2P,PipeG,:rated}

"""
    CondenserEvaporator2PMA(; side_1=(), side_2=(), fouling_m2K_W=1e-4, ...)

2상 유체와 습공기 사이의 관형 응축기·증발기다. A1, B1, A2, B2 순서로 연결한다.
벽에 축열이 없고 Q₁ + Q₂ = 0, T벽₂ − T벽₁ = R Q₁이다. 각 유로의 전열과 압력 손실은 등가 관에서 구한다.
정체 부근의 기체 저장 질량은 m = pV/(R T평), T평 = T초 + (1/2)(T출 − T초)로 근사한다.
출력은 각 유체가 받는 열 [W]이다. 이동 경계를 별도로 추적하지 않는다.
"""
const CondenserEvaporator2PMA = PhaseExchange{Pipe2P,PipeMA,:tube}

"""
    SystemLevelCondenserEvaporator2PMA(; side_1=(), side_2=(), rated_W=100, ...)

2상 유체와 습공기 사이의 정격 응축기·증발기다. A1, B1, A2, B2 순서로 연결한다.
UA = Q정격/ΔT설계 [W/K]인 단일 체적 근사다. 온도차를 생략하면 두 초기 온도 차의 절댓값을 쓴다.
정격 열량 대신 첫 유로의 정격 질량 유량과 출구 엔탈피를 주면 Q정격 = ṁ |h입구 − h출구|다. 유로 마찰은 등가 관에서 계산한다.
출력은 각 유체가 받는 열 [W]이다. 이동 경계를 별도로 추적하지 않는다.
"""
const SystemLevelCondenserEvaporator2PMA = PhaseExchange{Pipe2P,PipeMA,:rated}

"""
    CondenserEvaporatorTL2P(; side_1=(), side_2=(), fouling_m2K_W=1e-4, ...)

열액체와 2상 유체 사이의 관형 응축기·증발기다. A1, B1, A2, B2 순서로 연결한다.
벽에 축열이 없고 Q₁ + Q₂ = 0, T벽₂ − T벽₁ = R Q₁이다. 각 유로의 전열과 압력 손실은 등가 관에서 구한다.
출력은 각 유체가 받는 열 [W]이다. 이동 경계를 별도로 추적하지 않는다.
"""
const CondenserEvaporatorTL2P = PhaseExchange{PipeTL,Pipe2P,:tube}

"""
    PlateCondenserEvaporatorTL2P(; side_1=(), side_2=(), mixed_storage=nothing, ...)

열액체와 2상 유체 사이의 판형 응축기·증발기다. A1, B1, A2, B2 순서로 연결한다.
벽에 축열이 없고 Q₁ + Q₂ = 0, T벽₂ − T벽₁ = R Q₁이다. 단상 초기화에서 압력 손실은 Martin 식을 사용한다.
단상 초기화는 N개 판에 대해 유로당 (N+1)/2개 채널에 질량을 저장한다. 두 상 공존 초기화의 기본값은 등가 관이다.
정체 응축의 짧은 과도에는 mixed_storage=(liquid=…, vapor=…, liquid_per_kg=…, vapor_per_kg=…)를
지정해 구역별 저장량을 계산할 수 있다. zᵢ = zᵢ₀ exp(−βᵢ Δm)이며 βᵢ [kg⁻¹]는 별도 초기 실험값이다.
이 근사는 포화 돔 내부의 작은 질량 변화에만 사용한다.
출력은 각 유체가 받는 열 [W]이다. 이동 경계를 별도로 추적하지 않는다.
"""
const PlateCondenserEvaporatorTL2P = PhaseExchange{PipeTL,Pipe2P,:plate}

"""
    SystemLevelCondenserEvaporator2PTL(; side_1=(), side_2=(), rated_W=100, ...)

2상 유체와 열액체 사이의 정격 응축기·증발기다. A1, B1, A2, B2 순서로 연결한다.
UA = Q정격/ΔT설계 [W/K]인 단일 체적 근사다. 온도차를 생략하면 두 초기 온도 차의 절댓값을 쓴다.
정격 열량 대신 첫 유로의 정격 질량 유량과 출구 엔탈피를 주면 Q정격 = ṁ |h입구 − h출구|다. 유로 마찰은 등가 관에서 계산한다.
출력은 각 유체가 받는 열 [W]이다. 이동 경계를 별도로 추적하지 않는다.
"""
const SystemLevelCondenserEvaporator2PTL = PhaseExchange{Pipe2P,PipeTL,:rated}

function phase_channel(kind, settings, geometry)
    options = exchanger_options(settings, :side)
    for key in keys(options)
        if key in (:area_m2, :hydraulic_diameter_m, :length_m, :fluid_inertia, :dynamic_compressibility,
                :moisture_trace_gas_source)
            throw(ArgumentError("unsupported channel option $key"))
        end
    end
    values = merge(geometry, options)
    if haskey(values, :energy_spec)
        values = merge(values, (energy_spec=Symbol(values.energy_spec),))
    end
    if haskey(values, :humidity_spec)
        values = merge(values, (humidity_spec=Symbol(values.humidity_spec),))
    end
    return kind(; values...)
end

function PhaseExchange{A,B,Style}(; side_1=(), side_2=(), length_m=1.0, diameter_m=0.05, tubes=25,
        plates=25, width_m=0.5, gap_m=0.005, enlargement=1.17, fouling_m2K_W=1e-4,
        wall_K_W=0.0, rated_W=nothing, design_gap_K=nothing,
        rated_flow_kg_s=nothing, outlet_J_kg=nothing, mixed_storage=nothing) where {A,B,Style}
    if Style !== :plate && !isnothing(mixed_storage)
        throw(ArgumentError("mixed_storage requires a plate condenser evaporator"))
    end
    path = positive_liquid_parameter(length_m, :length_m)
    if Style === :plate
        count = positive_liquid_parameter(plates, :plates)
        width = positive_liquid_parameter(width_m, :width_m)
        gap = positive_liquid_parameter(gap_m, :gap_m)
        ratio = positive_liquid_parameter(enlargement, :enlargement)
        if !isinteger(count) || count < 3 || count > typemax(Int32) || !isodd(Int(count)) || ratio < 1
            throw(ArgumentError("odd plate count >= 3 and enlargement >= 1 required"))
        end
        area = count * width * path * ratio
        diameter = 2 * gap / ratio
        section = count * gap * width / 2
    else
        count = positive_liquid_parameter(tubes, :tubes)
        if !isinteger(count)
            throw(ArgumentError("tube count must be integral"))
        end
        diameter = positive_liquid_parameter(diameter_m, :diameter_m)
        area = count * π * diameter * path
        section = count * π * diameter^2 / 4
    end
    if !all(isfinite, (area, section, diameter)) || min(area, section, diameter) <= 0
        throw(ArgumentError("unrepresentable heat exchange geometry"))
    end
    geometry = (length_m=path, area_m2=section, hydraulic_diameter_m=diameter)
    left = phase_channel(A, side_1, geometry)
    right = phase_channel(B, side_2, geometry)
    wall = liquid_parameter(wall_K_W, :wall_K_W)
    fouling = liquid_parameter(fouling_m2K_W, :fouling_m2K_W)
    if wall < 0 || fouling < 0
        throw(ArgumentError("negative thermal resistance"))
    end
    if Style === :rated
        if !isnothing(outlet_J_kg) || !isnothing(rated_flow_kg_s)
            if !isnothing(rated_W) || isnothing(outlet_J_kg) || isnothing(rated_flow_kg_s) || left.energy_spec !== :enthalpy
                throw(ArgumentError("specify inlet enthalpy, outlet enthalpy and flow instead of rated_W"))
            end
            flow = positive_liquid_parameter(rated_flow_kg_s, :rated_flow_kg_s)
            outlet = liquid_parameter(outlet_J_kg, :outlet_J_kg)
            rated_W = flow * abs(left.initial_energy_value - outlet)
        end
        power = positive_liquid_parameter(isnothing(rated_W) ? 100.0 : rated_W, :rated_W)
        automatic = isnothing(design_gap_K)
        if automatic
            design_gap_K = abs(phase_temperature(left, initial_states(left)) - phase_temperature(right, initial_states(right)))
        end
        difference = positive_liquid_parameter(design_gap_K, :design_gap_K)
        return PhaseExchange{A,B,Style}(left, right, 0.0, power, difference, automatic, 0, nothing)
    end
    if !isnothing(rated_W) || !isnothing(design_gap_K) || !isnothing(rated_flow_kg_s) || !isnothing(outlet_J_kg)
        throw(ArgumentError("rating parameters require a system-level exchanger"))
    end
    plate_count = Style === :plate ? Int(count) : 0
    storage = isnothing(mixed_storage) ? nothing : phase_plate_storage(right, mixed_storage)
    return PhaseExchange{A,B,Style}(left, right, wall + 2 * fouling / area, 0.0, 0.0, false, plate_count, storage)
end

function with_domain_parameters(c::PhaseExchange, ports)
    offset = length(port_domains(c.first)) - 1
    left = with_domain_parameters(c.first, ports[1:offset])
    right = with_domain_parameters(c.second, ports[offset+1:end])
    # 회로에서 지정한 물성으로 설계점 온도 차를 다시 계산한다.
    difference = c.design_gap_K
    if c.automatic_gap
        gap = abs(phase_temperature(left, initial_states(left)) - phase_temperature(right, initial_states(right)))
        difference = positive_liquid_parameter(gap, :design_gap_K)
    end
    return typeof(c)(left, right, c.resistance_K_W, c.rated_W, difference, c.automatic_gap, c.plate_count, c.mixed_storage)
end

port_domains(c::PhaseExchange) = (port_domains(c.first)[1:end-1]..., port_domains(c.second)[1:end-1]...)
port_node_suffixes(c::PhaseExchange) = (port_node_suffixes(c.first)[1:end-1]..., port_node_suffixes(c.second)[1:end-1]...)
component_outputs(::PhaseExchange) = 2
component_states(c::PhaseExchange) = component_states(c.first) + component_states(c.second)
component_internals(c::PhaseExchange) = component_internals(c.first) + component_internals(c.second) + 3
is_linear(::PhaseExchange) = false
has_state_dependent_coefficients(::PhaseExchange) = true

function phase_temperature(pipe::Pipe2P, values)
    pressure, energy = values[1:2]
    normalized = first(two_phase_normalized_energy(pipe.fluid, energy, pressure))
    return two_phase_temperature(pipe.fluid, normalized, pressure)
end

phase_temperature(::Union{PipeTL,PipeG,PipeMA}, values) = values[2]

function initial_states(c::PhaseExchange)
    return vcat(initial_states(c.first), initial_states(c.second))
end

function initial_internals(c::PhaseExchange)
    one = phase_temperature(c.first, initial_states(c.first))
    two = phase_temperature(c.second, initial_states(c.second))
    return vcat(initial_internals(c.first), one, initial_internals(c.second), two, 0.0)
end

# 각 관의 마지막 포트는 네트워크 밖으로 노출하지 않는 열 포트다.
function phase_view(c, view, index)
    pipe = index == 1 ? c.first : c.second
    offset = index == 1 ? 0 : length(port_domains(c.first)) - 1
    start = first(view.internals) + (index - 1) * (component_internals(c.first) + 1)
    wall = start + component_internals(pipe)
    nodes = [port_node(view, offset + i) for i in 1:length(port_domains(pipe))-1]
    push!(nodes, wall)
    first_state = first(view.states) + (index - 1) * component_states(c.first)
    states = first_state:(first_state + component_states(pipe) - 1)
    return LocalView(nodes, start:(wall-1), states, 1:0, 1:0, 1:0)
end

function limit_newton_step!(c::PhaseExchange, view, point, step)
    limit_newton_step!(c.first, phase_view(c, view, 1), point, step)
    limit_newton_step!(c.second, phase_view(c, view, 2), point, step)
    return nothing
end

function phase_equations!(residual, jacobian, pipe, view, point, mode)
    return evaluate!(residual, jacobian, pipe, view, point, mode)
end

function phase_equations!(residual, jacobian, pipe::Pipe2P, view, point, mode)
    for i in 1:2
        evaluate_pipe_2p_port!(residual, jacobian, pipe, view, point, i)
    end
    return phase_pipe_heat!(residual, jacobian, pipe, view, point)
end

function phase_pipe_heat!(residual, jacobian, pipe::Pipe2P, view, point)
    heat = last(view.internals)
    wall = last(view.nodes)
    columns = (view.internals[1], view.internals[4], view.nodes[2], view.nodes[4], wall, heat)
    values = (internal(point, view, 1), internal(point, view, 4), across(point, view, 2),
        across(point, view, 4), point.z[wall], point.z[heat])
    flow_a, flow_b, energy_a, energy_b, wall_K, heat_W = seed_duals(values)
    pressure = state(point, view, 1)
    energy = state(point, view, 2)
    inlet = flow_a >= flow_b ? energy_a : energy_b
    # 열팽창에 따른 양 끝의 동시 배출이나 동시 흡입은 관통 유량이 아니다.
    # 대류 구역에는 실제로 반대편까지 흐르는 질량만 전달한다.
    rate = max(min(flow_a, -flow_b), min(flow_b, -flow_a), zero(flow_a))
    if rate <= 0
        # 정지 상태에서 증발·응축 대류가 남지 않게 전도 항만 사용한다.
        fluid = pipe.fluid
        conductivity = two_phase_bilinear_nearest(fluid.unorm, fluid.pressures_Pa,
            fluid.conductivity_W_mK, 1.0, pressure)
        area = 4 * pipe.area_m2 * pipe.length_m / pipe.hydraulic_diameter_m
        temperature = phase_temperature(pipe, (pressure, energy))
        power = conductivity * area / pipe.hydraulic_diameter_m * (wall_K - temperature)
    else
        # 외측 막과 오염은 벽 반대편에서 계산한다. 이쪽 경계는 외측 저항 0이다.
        channel = ThreeZonePipe2P(pipe, Inf, 1.0)
        power, _ = zone_transfer(channel, pressure, energy, inlet, rate, wall_K)
    end
    balance = heat_W - power
    add_flow!(residual, view, 5, heat_W.value)
    add_jacobian!(jacobian, wall, heat, 1.0)
    stamp_dual_rows!(residual, jacobian, (heat,), columns, (balance,))
    return nothing
end

function evaluate!(residual, jacobian, c::PhaseExchange, view, point, mode)
    left = phase_view(c, view, 1)
    right = phase_view(c, view, 2)
    if c.rated_W > 0
        evaluate!(residual, jacobian, c.first, left, point, mode)
        evaluate!(residual, jacobian, c.second, right, point, mode)
    else
        phase_equations!(residual, jacobian, c.first, left, point, mode)
        phase_equations!(residual, jacobian, c.second, right, point, mode)
    end
    first_wall = last(left.nodes)
    second_wall = last(right.nodes)
    heat = last(view.internals)
    # 열유량은 1번에서 2번으로 흐를 때 양수다.
    residual[first_wall] += point.z[heat]
    residual[second_wall] -= point.z[heat]
    add_jacobian!(jacobian, first_wall, heat, 1.0)
    add_jacobian!(jacobian, second_wall, heat, -1.0)
    if c.rated_W > 0
        first_K = phase_temperature(c.first, @view point.x[left.states])
        second_K = phase_temperature(c.second, @view point.x[right.states])
        residual[heat] += point.z[heat] - c.rated_W * (first_K - second_K) / c.design_gap_K
        add_jacobian!(jacobian, heat, heat, 1.0)
    else
        residual[heat] += point.z[first_wall] - point.z[second_wall] - c.resistance_K_W * point.z[heat]
        add_jacobian!(jacobian, heat, first_wall, 1.0)
        add_jacobian!(jacobian, heat, second_wall, -1.0)
        add_jacobian!(jacobian, heat, heat, -c.resistance_K_W)
    end
    return nothing
end

# 관형의 기체 출구 온도를 에너지 상태로 쓰고 평균 밀도에서 질량을 계산한다.
# R2026a의 정체 부근에서 ΔT입/ΔT출 ≈ -1/2(G), 0(MA)이므로 양 끝 평균 기울기는 1/4, 1/2이다.
phase_temperature_weight(::PipeG) = 0.25
phase_temperature_weight(::PipeMA) = 0.5

# T평 = T초 + w(T출 − T초), m = pV/(R T평), U = m u(T출).
# 기존 관이 준 ṁ, Φ, 수증기 유량을 보존하며 m과 온도의 관계만 바꾼다.
function phase_storage_rates!(dx, pipe, view, point)
    pressure = state(point, view, 1)
    temperature = state(point, view, 2)
    weight = phase_temperature_weight(pipe)
    average_K = pipe.initial_temperature_K + weight * (temperature - pipe.initial_temperature_K)
    ratio = average_K / temperature
    pressure_rate = dx[view.states[1]]
    temperature_rate = dx[view.states[2]]
    # 같은 순 에너지와 수증기 유량에서 상태 변화율은 질량에 반비례한다.
    dx[view.states[2]] = ratio * temperature_rate
    if pipe isa PipeMA
        dx[view.states[3]] *= ratio
    end
    # ṗ/p = ṁ/m + Ṙ/R + Ṫ평/T평. 기존 관의 Ṫ출/T출 항을 교체한다.
    dx[view.states[1]] = ratio * pressure_rate + (weight - ratio) * pressure / temperature * temperature_rate
    return nothing
end

# 관형 습공기 열교환기의 전도항은 입출구 열전도도의 평균을 쓴다.
# 대류 및 응결 식은 기존 PipeMA를 유지한다.
function phase_equations!(residual, jacobian, pipe::PipeMA, view, point, mode)
    evaluate!(residual, jacobian, pipe, view, point, mode)
    temperature = state(point, view, 2)
    humidity = state(point, view, 3)
    wall = last(view.nodes)
    heat = pipe_ma_heat_column(view)
    inlet_K = pipe.initial_temperature_K
    conductivity_in = moist_air_pipe_properties(pipe.air, inlet_K, humidity)[3]
    conductivity_out = moist_air_pipe_properties(pipe.air, temperature, humidity)[3]
    area = 4 * pipe.area_m2 * pipe.length_m / pipe.hydraulic_diameter_m
    change_W_K = (conductivity_in - conductivity_out) * area / (2 * pipe.hydraulic_diameter_m)
    residual[heat] -= change_W_K * (point.z[wall] - temperature)
    add_jacobian!(jacobian, heat, wall, -change_W_K)
    return nothing
end

function state_derivatives!(dx, c::PhaseExchange, view, point, mode)
    state_derivatives!(dx, c.first, phase_view(c, view, 1), point, mode)
    second = phase_view(c, view, 2)
    state_derivatives!(dx, c.second, second, point, mode)
    if c.rated_W == 0 && c.second isa Union{PipeG,PipeMA}
        phase_storage_rates!(dx, c.second, second, point)
    end
    return nothing
end

function component_outputs!(outputs, c::PhaseExchange, view, point, mode)
    outputs[view.outputs[1]] = -point.z[last(view.internals)]
    outputs[view.outputs[2]] = point.z[last(view.internals)]
    return nothing
end

const PHASE_TUBE_KEYS = (side_1=:side_1, side_2=:side_2, length_m=:length_m, diameter_m=:diameter_m,
    tubes=:tubes, wall_K_W=:wall_K_W, fouling_m2K_W=:fouling_m2K_W)
const PHASE_PLATE_KEYS = (side_1=:side_1, side_2=:side_2, length_m=:length_m, width_m=:width_m,
    mixed_storage=:mixed_storage,
    plates=:plates, gap_m=:gap_m, enlargement=:enlargement, wall_K_W=:wall_K_W, fouling_m2K_W=:fouling_m2K_W)
const PHASE_RATED_KEYS = (side_1=:side_1, side_2=:side_2, length_m=:length_m, diameter_m=:diameter_m,
    tubes=:tubes, rated_W=:rated_W, design_gap_K=:design_gap_K,
    rated_flow_kg_s=:rated_flow_kg_s, outlet_J_kg=:outlet_J_kg)
register_network_component!("system_level_heat_exchanger_2p_2p", SystemLevelHeatExchanger2P2P, PHASE_RATED_KEYS)
register_network_component!("condenser_evaporator_2p_g", CondenserEvaporator2PG, PHASE_TUBE_KEYS)
register_network_component!("system_level_condenser_evaporator_2p_g", SystemLevelCondenserEvaporator2PG, PHASE_RATED_KEYS)
register_network_component!("condenser_evaporator_2p_ma", CondenserEvaporator2PMA, PHASE_TUBE_KEYS)
register_network_component!("system_level_condenser_evaporator_2p_ma", SystemLevelCondenserEvaporator2PMA, PHASE_RATED_KEYS)
register_network_component!("condenser_evaporator_tl_2p", CondenserEvaporatorTL2P, PHASE_TUBE_KEYS)
register_network_component!("plate_condenser_evaporator_tl_2p", PlateCondenserEvaporatorTL2P, PHASE_PLATE_KEYS)
register_network_component!("system_level_condenser_evaporator_2p_tl", SystemLevelCondenserEvaporator2PTL, PHASE_RATED_KEYS)
