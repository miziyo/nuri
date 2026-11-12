# 대수 절점의 열수지를 먼저 풀어 중앙 적분기에 명시적 온도 미분을 제공한다.

import NuriCore

"""
    ThermalNetworkBlock(network)

회로망을 복사하고 `G_aa T_a = q_a - G_as T_s - G_af T_f`와
`C_s dT_s/dt = q_s - G_ss T_s - G_sa T_a - G_sf T_f`를 조립한다.
온도는 [K], 열용량은 [J/K], 컨덕턴스는 [W/K]다.
빈 회로망이나 상태·고정 절점에 닿지 않는 대수 절점에는 `ArgumentError`를 던진다.
"""
struct ThermalNetworkBlock <: Block
    network::ThermalNetwork
    state_nodes::Vector{Int}
    algebraic_nodes::Vector{Int}
    fixed_nodes::Vector{Int}
    input_nodes::Vector{Int}
    input_is_temperature::BitVector
    capacity_J_K::Vector{Float64}
    initial_temperature_K::Vector{Float64}
    fixed_temperature_K::Vector{Float64}
    heat_source_W::Vector{Float64}
    conductance_ss_W_K::Matrix{Float64}
    conductance_sa_W_K::Matrix{Float64}
    conductance_sf_W_K::Matrix{Float64}
    conductance_aa_W_K::Matrix{Float64}
    conductance_as_W_K::Matrix{Float64}
    conductance_af_W_K::Matrix{Float64}
end

function check_anchored_algebraic_nodes(network, adjacency, state_nodes, fixed_nodes, algebraic_nodes)
    # 열용량은 순간 온도를, 온도원은 경계 온도를 정하므로 둘 다 기준점이다.
    reached = falses(length(network.nodes))
    pending = [state_nodes; fixed_nodes]
    for node in pending
        reached[node] = true
    end
    while isempty(pending) == false
        node = pop!(pending)
        for neighbor in adjacency[node]
            if reached[neighbor] == false
                reached[neighbor] = true
                push!(pending, neighbor)
            end
        end
    end
    for node in algebraic_nodes
        if reached[node] == false
            throw(ArgumentError("floating algebraic node $(network.nodes[node])"))
        end
    end
end

function ThermalNetworkBlock(network::ThermalNetwork)
    if isempty(network.connections)
        throw(ArgumentError("thermal network has no components"))
    end
    snapshot = deepcopy(network)
    node_count = length(snapshot.nodes)
    conductance_W_K = zeros(node_count, node_count)
    heat_source_W = zeros(node_count)
    fixed_temperature_K = zeros(node_count)
    adjacency = [Int[] for node in 1:node_count]
    state_nodes = Int[]
    fixed_nodes = Int[]
    input_nodes = Int[]
    input_is_temperature = BitVector()
    capacity_J_K = Float64[]
    initial_temperature_K = Float64[]

    for connection in snapshot.connections
        component = connection.component
        node = connection.nodes[1]
        if component isa ThermalResistor
            other_node = connection.nodes[2]
            conductance = 1 / component.resistance_K_W
            # 두 절점에서 같은 열유량을 반대 부호로 세어 에너지를 보존한다.
            conductance_W_K[node, node] += conductance
            conductance_W_K[other_node, other_node] += conductance
            conductance_W_K[node, other_node] -= conductance
            conductance_W_K[other_node, node] -= conductance
            push!(adjacency[node], other_node)
            push!(adjacency[other_node], node)
        elseif component isa ThermalCapacitor
            push!(state_nodes, node)
            push!(capacity_J_K, component.capacity_J_K)
            push!(initial_temperature_K, component.initial_temperature_K)
        elseif component isa HeatSource
            heat_source_W[node] += component.heat_flow_W
        elseif component isa FixedTemperature
            push!(fixed_nodes, node)
            fixed_temperature_K[node] = component.temperature_K
        elseif component isa ControlledHeatSource
            push!(input_nodes, node)
            push!(input_is_temperature, false)
        elseif component isa ControlledTemperature
            push!(fixed_nodes, node)
            push!(input_nodes, node)
            push!(input_is_temperature, true)
        end
    end
    algebraic_nodes = Int[]
    for node in 1:node_count
        if node ∉ state_nodes && node ∉ fixed_nodes
            push!(algebraic_nodes, node)
        end
    end
    check_anchored_algebraic_nodes(snapshot, adjacency, state_nodes, fixed_nodes, algebraic_nodes)
    return ThermalNetworkBlock(snapshot, state_nodes, algebraic_nodes, fixed_nodes,
        input_nodes, input_is_temperature, capacity_J_K, initial_temperature_K,
        fixed_temperature_K, heat_source_W,
        conductance_W_K[state_nodes, state_nodes],
        conductance_W_K[state_nodes, algebraic_nodes],
        conductance_W_K[state_nodes, fixed_nodes],
        conductance_W_K[algebraic_nodes, algebraic_nodes],
        conductance_W_K[algebraic_nodes, state_nodes],
        conductance_W_K[algebraic_nodes, fixed_nodes])
end

"""
    n_states(block::ThermalNetworkBlock)

`C_s dT_s/dt = ΣQ_s`를 적분할 상태 절점 수를 반환한다.
"""
function n_states(block::ThermalNetworkBlock)
    return length(block.state_nodes)
end

"""
    initial_state(block::ThermalNetworkBlock)

열용량 추가 순서의 `T_s(0) = T0` [K]를 새 벡터로 반환한다.
"""
function initial_state(block::ThermalNetworkBlock)
    return copy(block.initial_temperature_K)
end

"""
    n_inputs(block::ThermalNetworkBlock)

제어 열원 `Q = u` [W]와 제어 온도원 `T = u` [K]의 총 포트 수를 반환한다.
"""
function n_inputs(block::ThermalNetworkBlock)
    return length(block.input_nodes)
end

"""
    n_outputs(block::ThermalNetworkBlock)

등록한 `y = T` [K] 및 `y = (T_a - T_b)/R` [W]의 총 포트 수를 반환한다.
"""
function n_outputs(block::ThermalNetworkBlock)
    return length(block.network.outputs)
end

"""
    has_direct_feedthrough(block::ThermalNetworkBlock)

현재 출력 `y = g(x,u,t)`가 현재 입력에 직접 의존할 수 있는지 반환한다.
입력이 없거나 모든 출력이 상태 온도 `y = x` [K]이면 `false`다.
"""
function has_direct_feedthrough(block::ThermalNetworkBlock)
    if n_inputs(block) == 0
        return false
    end
    for output in block.network.outputs
        if output isa HeatFlowOutput
            return true
        end
        if output.node ∉ block.state_nodes
            return true
        end
    end
    return false
end

function thermal_values(block, x, u)
    temperature_K = copy(block.fixed_temperature_K)
    heat_flow_W = copy(block.heat_source_W)
    temperature_K[block.state_nodes] = x
    for port in eachindex(block.input_nodes)
        node = block.input_nodes[port]
        if block.input_is_temperature[port]
            temperature_K[node] = u[port]
        else
            heat_flow_W[node] += u[port]
        end
    end
    if isempty(block.algebraic_nodes) == false
        # 열용량이 없는 절점은 순간 열수지가 0이 되도록 온도를 정한다.
        right_hand_side_W = heat_flow_W[block.algebraic_nodes]
        right_hand_side_W -= block.conductance_as_W_K * x
        right_hand_side_W -= block.conductance_af_W_K * temperature_K[block.fixed_nodes]
        temperature_K[block.algebraic_nodes] = NuriCore.solve_dense(
            block.conductance_aa_W_K, right_hand_side_W)
    end
    return temperature_K, heat_flow_W
end

"""
    derivatives!(dx, block::ThermalNetworkBlock, x, u, t)

대수 온도를 구한 뒤 `dT_s/dt = (q_s - G_ss T_s - G_sa T_a - G_sf T_f)/C_s`를
`dx` [K/s]에 쓴다. `x`는 온도 [K], `u`는 부품별 [W] 또는 [K], `t`는 [s]다.
대수 방정식의 특이 행렬 오류는 `ArgumentError`로 전달한다.
"""
function derivatives!(dx, block::ThermalNetworkBlock, x, u, t)
    temperature_K, heat_flow_W = thermal_values(block, x, u)
    net_heat_W = heat_flow_W[block.state_nodes]
    net_heat_W -= block.conductance_ss_W_K * x
    net_heat_W -= block.conductance_sa_W_K * temperature_K[block.algebraic_nodes]
    net_heat_W -= block.conductance_sf_W_K * temperature_K[block.fixed_nodes]
    for i in eachindex(dx)
        dx[i] = net_heat_W[i] / block.capacity_J_K[i]
    end
    return nothing
end

"""
    outputs!(y, block::ThermalNetworkBlock, x, u, t)

등록 순서로 `y = T_node` [K] 또는 `y = (T_a - T_b)/R` [W]를 쓴다.
`x`는 온도 [K], `u`는 부품별 [W] 또는 [K], `t`는 [s]다.
대수 방정식이 필요하면 먼저 풀며 특이 행렬은 `ArgumentError`를 발생시킨다.
"""
function outputs!(y, block::ThermalNetworkBlock, x, u, t)
    if has_direct_feedthrough(block) == false && n_inputs(block) > 0
        # 피드백의 현재 입력이 아직 없어도 상태 온도는 이미 정해져 있다.
        for (port, output) in enumerate(block.network.outputs)
            state_index = findfirst(==(output.node), block.state_nodes)
            y[port] = x[state_index]
        end
        return nothing
    end
    temperature_K, heat_flow_W = thermal_values(block, x, u)
    for (port, output) in enumerate(block.network.outputs)
        if output isa TemperatureOutput
            y[port] = temperature_K[output.node]
        else
            connection = block.network.connections[output.component]
            first_temperature_K = temperature_K[connection.nodes[1]]
            second_temperature_K = temperature_K[connection.nodes[2]]
            y[port] = (first_temperature_K - second_temperature_K) / connection.component.resistance_K_W
        end
    end
    return nothing
end
