# 대수 절점의 열수지를 먼저 풀어 중앙 적분기에 명시적 온도 미분을 제공한다.

import NuriCore
using SparseArrays: SparseMatrixCSC, sparse, rowvals, nonzeros, nzrange

"""
    ThermalNetworkBlock(network)

회로망을 복사하고 대수 절점의 열수지와 상태 절점의 미분 방정식을 조립한다.
컨덕턴스는 희소 행렬로 저장한다. 선형 회로망의 대수 행렬은 한 번 분해해 재사용한다.

    G_aa T_a + G_as T_s + G_af T_f - q_a + ΣQ_a,nonlinear = 0
    C_s dT_s/dt = q_s - G_ss T_s - G_sa T_a - G_sf T_f - ΣQ_s,nonlinear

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
    state_index::Vector{Int}
    adjacency::Vector{Vector{Int}}
    capacity_J_K::Vector{Float64}
    initial_temperature_K::Vector{Float64}
    fixed_temperature_K::Vector{Float64}
    heat_source_W::Vector{Float64}
    conductance_ss_W_K::SparseMatrixCSC{Float64, Int}
    conductance_sa_W_K::SparseMatrixCSC{Float64, Int}
    conductance_sf_W_K::SparseMatrixCSC{Float64, Int}
    conductance_aa_W_K::SparseMatrixCSC{Float64, Int}
    conductance_as_W_K::SparseMatrixCSC{Float64, Int}
    conductance_af_W_K::SparseMatrixCSC{Float64, Int}
    algebraic_factorization::Union{Nothing, NuriCore.LUFactorization}
    nonlinear_components::Vector{NonlinearThermalConnection}
    nonlinear_solver::NuriCore.NewtonSolver
end

# 부품의 성질과 조립 메서드를 이 파일에 모아 새 부품을 메서드로 확장한다.
node_count(::ThermalComponent) = 1
node_count(::ThermalResistor) = 2
node_count(::ThermalRadiation) = 2

is_capacitor(::ThermalComponent) = false
is_capacitor(::ThermalCapacitor) = true

is_temperature_source(::ThermalComponent) = false
is_temperature_source(::FixedTemperature) = true
is_temperature_source(::ControlledTemperature) = true

# 생성자 안에서만 사용하는 조립 저장소다. 추가 순서가 상태와 포트 순서를 정한다.
struct ThermalAssembly
    conductance_rows::Vector{Int}
    conductance_columns::Vector{Int}
    conductance_values_W_K::Vector{Float64}
    heat_source_W::Vector{Float64}
    fixed_temperature_K::Vector{Float64}
    adjacency::Vector{Vector{Int}}
    state_nodes::Vector{Int}
    fixed_nodes::Vector{Int}
    input_nodes::Vector{Int}
    input_is_temperature::BitVector
    capacity_J_K::Vector{Float64}
    initial_temperature_K::Vector{Float64}
    algebraic_nodes::Vector{Int}
    nonlinear_components::Vector{NonlinearThermalConnection}
end

function add_conductance!(assembly, row, column, conductance_W_K)
    push!(assembly.conductance_rows, row)
    push!(assembly.conductance_columns, column)
    push!(assembly.conductance_values_W_K, conductance_W_K)
    return nothing
end

function add_to_assembly!(assembly, component::ThermalComponent, nodes)
    # 조립 메서드가 없는 부품을 조용히 무시하면 틀린 회로를 풀게 된다.
    # 새 부품 타입은 자기 add_to_assembly! 메서드를 반드시 정의해야 한다.
    throw(ArgumentError("no assembly method for component type $(typeof(component))"))
end

function add_to_assembly!(assembly, component::ThermalResistor, nodes)
    node = nodes[1]
    other_node = nodes[2]
    conductance_W_K = 1 / component.resistance_K_W
    # Q_ab = (T_a - T_b)/R를 두 절점에서 같은 크기, 반대 부호로 센다.
    # 온도는 연결 절점에 공통인 across 변수, 열유량은 절점에서 합산하는 through 변수다.
    # 같은 컨덕턴스를 양쪽 비대각에 쓰므로 G는 대칭이다.
    add_conductance!(assembly, node, node, conductance_W_K)
    add_conductance!(assembly, other_node, other_node, conductance_W_K)
    add_conductance!(assembly, node, other_node, -conductance_W_K)
    add_conductance!(assembly, other_node, node, -conductance_W_K)
    push!(assembly.adjacency[node], other_node)
    push!(assembly.adjacency[other_node], node)
    return nothing
end

function add_to_assembly!(assembly, component::ThermalCapacitor, nodes)
    # C dT/dt = ΣQ이므로 열용량 절점의 온도가 적분할 상태가 된다.
    # T(0) = T0를 열용량 추가 순서대로 보관한다.
    node = nodes[1]
    push!(assembly.state_nodes, node)
    push!(assembly.capacity_J_K, component.capacity_J_K)
    push!(assembly.initial_temperature_K, component.initial_temperature_K)
    return nothing
end

function add_to_assembly!(assembly, component::ThermalRadiation, nodes)
    # 비선형 열유량은 G에 넣지 않고 매 잔차 평가에서 계산한다.
    push!(assembly.nonlinear_components, NonlinearThermalConnection(component, copy(nodes)))
    push!(assembly.adjacency[nodes[1]], nodes[2])
    push!(assembly.adjacency[nodes[2]], nodes[1])
    return nothing
end

function add_to_assembly!(assembly, component::HeatSource, nodes)
    # q_node = ΣQ_source이므로 같은 절점의 일정 열원을 추가 순서대로 합한다.
    assembly.heat_source_W[nodes[1]] += component.heat_flow_W
    return nothing
end

function add_to_assembly!(assembly, component::FixedTemperature, nodes)
    # T_node = T_fixed인 절점은 미분하지 않고 경계 온도로 사용한다.
    node = nodes[1]
    push!(assembly.fixed_nodes, node)
    assembly.fixed_temperature_K[node] = component.temperature_K
    return nothing
end

function add_to_assembly!(assembly, component::ControlledHeatSource, nodes)
    # Q_node = u_port를 열수지에 더하도록 열유량 입력 포트를 등록한다.
    push!(assembly.input_nodes, nodes[1])
    push!(assembly.input_is_temperature, false)
    return nothing
end

function add_to_assembly!(assembly, component::ControlledTemperature, nodes)
    # T_node = u_port이므로 고정 절점과 온도 입력 포트 양쪽에 등록한다.
    node = nodes[1]
    push!(assembly.fixed_nodes, node)
    push!(assembly.input_nodes, node)
    push!(assembly.input_is_temperature, true)
    return nothing
end

function check_anchored_algebraic_nodes(network, adjacency, state_nodes, fixed_nodes, algebraic_nodes)
    # 열용량은 순간 온도를, 온도원은 경계 온도를 정하므로 둘 다 기준점이다.
    # 기준점이 없는 연결 성분에서는 내부 열교환이 한 절점에서 나가고 다른 절점으로 들어와 상쇄된다.
    # 그래서 성분의 잔차를 모두 더하면 온도와 무관한 열원의 합만 남는다.
    # 이 합의 온도 미분은 0이므로 야코비안(선형이면 G_aa)의 그 성분 행을 모두 더하면 영벡터다.
    # 행들이 일차 종속이므로 야코비안은 특이 행렬이고 온도가 하나로 정해지지 않는다.
    reached = falses(length(network.nodes))
    pending = [state_nodes; fixed_nodes]
    for node in pending
        reached[node] = true
    end
    while !isempty(pending)
        node = pop!(pending)
        for neighbor in adjacency[node]
            if !reached[neighbor]
                reached[neighbor] = true
                push!(pending, neighbor)
            end
        end
    end
    for node in algebraic_nodes
        if !reached[node]
            throw(ArgumentError("floating algebraic node $(network.nodes[node])"))
        end
    end
end

function ThermalNetworkBlock(network::ThermalNetwork)
    if isempty(network.connections)
        throw(ArgumentError("thermal network has no components"))
    end
    snapshot = deepcopy(network)
    total_nodes = length(snapshot.nodes)
    assembly = ThermalAssembly(Int[], Int[], Float64[], zeros(total_nodes),
        zeros(total_nodes), [Int[] for node in 1:total_nodes], Int[], Int[], Int[],
        BitVector(), Float64[], Float64[], Int[], NonlinearThermalConnection[])
    for connection in snapshot.connections
        add_to_assembly!(assembly, connection.component, connection.nodes)
    end
    state_nodes = assembly.state_nodes
    fixed_nodes = assembly.fixed_nodes
    algebraic_nodes = assembly.algebraic_nodes
    state_index = zeros(Int, total_nodes)
    for (index, node) in enumerate(state_nodes)
        state_index[node] = index
    end
    is_fixed = falses(total_nodes)
    is_fixed[fixed_nodes] .= true
    for node in 1:total_nodes
        if state_index[node] == 0 && !is_fixed[node]
            push!(algebraic_nodes, node)
        end
    end
    check_anchored_algebraic_nodes(snapshot, assembly.adjacency, state_nodes, fixed_nodes, algebraic_nodes)
    # 같은 위치의 삼중항을 합해 각 절점의 컨덕턴스를 조립한다.
    conductance_W_K = sparse(assembly.conductance_rows, assembly.conductance_columns,
        assembly.conductance_values_W_K, total_nodes, total_nodes)
    conductance_aa_W_K = conductance_W_K[algebraic_nodes, algebraic_nodes]
    algebraic_factorization = nothing
    if !isempty(algebraic_nodes) && isempty(assembly.nonlinear_components)
        # G_aa는 시간에 따라 변하지 않으므로 분해는 한 번만 한다.
        algebraic_factorization = NuriCore.lu_factorize(Matrix(conductance_aa_W_K))
    end
    return ThermalNetworkBlock(snapshot, state_nodes, algebraic_nodes, fixed_nodes,
        assembly.input_nodes, assembly.input_is_temperature, state_index, assembly.adjacency,
        assembly.capacity_J_K,
        assembly.initial_temperature_K, assembly.fixed_temperature_K, assembly.heat_source_W,
        conductance_W_K[state_nodes, state_nodes],
        conductance_W_K[state_nodes, algebraic_nodes],
        conductance_W_K[state_nodes, fixed_nodes],
        conductance_aa_W_K,
        conductance_W_K[algebraic_nodes, state_nodes],
        conductance_W_K[algebraic_nodes, fixed_nodes],
        algebraic_factorization, assembly.nonlinear_components, NuriCore.NewtonSolver())
end

"""
    n_states(block::ThermalNetworkBlock)

열용량의 온도를 적분할 상태 절점 수 [무차원]를 반환한다.

    C_s dT_s/dt = ΣQ_s
"""
function n_states(block::ThermalNetworkBlock)
    return length(block.state_nodes)
end

"""
    initial_state(block::ThermalNetworkBlock)

열용량 추가 순서의 초기 온도 [K]를 새 벡터로 반환한다.

    T_s(0) = T0
"""
function initial_state(block::ThermalNetworkBlock)
    return copy(block.initial_temperature_K)
end

"""
    n_inputs(block::ThermalNetworkBlock)

제어 열원 [W]와 제어 온도원 [K]의 총 입력 포트 수 [무차원]를 반환한다.

    Q = u_heat
    T = u_temperature
"""
function n_inputs(block::ThermalNetworkBlock)
    return length(block.input_nodes)
end

"""
    n_outputs(block::ThermalNetworkBlock)

등록한 온도 [K] 및 열유량 [W]의 총 출력 포트 수 [무차원]를 반환한다.

    y_temperature = T
    y_heat = Q_ab(T_a, T_b)
"""
function n_outputs(block::ThermalNetworkBlock)
    return length(block.network.outputs)
end

"""
    has_direct_feedthrough(block::ThermalNetworkBlock)

현재 출력이 현재 입력에 직접 의존할 수 있는지 반환한다.
입력이 없거나 모든 출력이 상태 온도 [K]이면 `false`다.

    y = g(x,u,t)
"""
function has_direct_feedthrough(block::ThermalNetworkBlock)
    if n_inputs(block) == 0
        return false
    end
    for output in block.network.outputs
        if output_has_direct_feedthrough(output, block)
            return true
        end
    end
    return false
end

function output_has_direct_feedthrough(output::HeatFlowOutput, block)
    return true
end

function output_has_direct_feedthrough(output::TemperatureOutput, block)
    return block.state_index[output.node] == 0
end

struct ThermalWorkspace
    temperature_K::Vector{Float64}
    heat_flow_W::Vector{Float64}
    fixed_temperature_K::Vector{Float64}
    algebraic_rhs_W::Vector{Float64}
    algebraic_temperature_K::Vector{Float64}
    net_heat_W::Vector{Float64}
end

function simulation_workspace(block::ThermalNetworkBlock)
    node_count = length(block.network.nodes)
    algebraic_count = length(block.algebraic_nodes)
    return ThermalWorkspace(zeros(node_count), zeros(node_count),
        zeros(length(block.fixed_nodes)), zeros(algebraic_count), zeros(algebraic_count),
        zeros(n_states(block)))
end

function subtract_product!(result, matrix::SparseMatrixCSC, vector)
    # CSC는 열마다 0이 아닌 값의 행 번호와 값을 연속해서 저장한다.
    rows = rowvals(matrix)
    values = nonzeros(matrix)
    for column in axes(matrix, 2)
        for index in nzrange(matrix, column)
            row = rows[index]
            result[row] -= values[index] * vector[column]
        end
    end
    return nothing
end

function thermal_values!(workspace, block, x, u)
    temperature_K = workspace.temperature_K
    heat_flow_W = workspace.heat_flow_W
    # 고정 온도와 열원을 복원한 뒤 상태와 입력을 반영한다.
    copyto!(temperature_K, block.fixed_temperature_K)
    copyto!(heat_flow_W, block.heat_source_W)
    for (index, node) in enumerate(block.state_nodes)
        temperature_K[node] = x[index]
    end
    for port in eachindex(block.input_nodes)
        node = block.input_nodes[port]
        if block.input_is_temperature[port]
            temperature_K[node] = u[port]
        else
            heat_flow_W[node] += u[port]
        end
    end
    for (index, node) in enumerate(block.fixed_nodes)
        workspace.fixed_temperature_K[index] = temperature_K[node]
    end
    if !isempty(block.algebraic_nodes)
        # 열용량이 없는 절점은 순간 열수지가 0이 되도록 온도를 먼저 정한다.
        # 이 온도가 상태 절점에 흐르는 열유량을 정하므로 상태 미분보다 먼저 풀어야 한다.
        # b_a = q_a - G_as T_s - G_af T_f를 조립한다.
        right_hand_side_W = workspace.algebraic_rhs_W
        for (index, node) in enumerate(block.algebraic_nodes)
            right_hand_side_W[index] = heat_flow_W[node]
        end
        subtract_product!(right_hand_side_W, block.conductance_as_W_K, x)
        subtract_product!(right_hand_side_W, block.conductance_af_W_K, workspace.fixed_temperature_K)
        # 선형 열수지 G_aa T_a = b_a는 저장된 분해로 푼다.
        factorization = block.algebraic_factorization
        algebraic_temperature_K = workspace.algebraic_temperature_K
        if !isnothing(factorization)
            NuriCore.lu_solve!(algebraic_temperature_K, factorization, right_hand_side_W)
        else
            copyto!(algebraic_temperature_K, solve_thermal_algebraic(
                block, temperature_K, right_hand_side_W))
        end
        for (index, node) in enumerate(block.algebraic_nodes)
            temperature_K[node] = algebraic_temperature_K[index]
        end
    end
    return temperature_K, heat_flow_W
end

"""
    derivatives!(dx, block::ThermalNetworkBlock, x, u, t)

대수 온도를 구한 뒤 상태의 온도 미분을 `dx` [K/s]에 쓴다.
마지막 인자로 `simulation_workspace(block)`의 결과를 넘기면 온도와 열유량 배열을 재사용한다.

    dT_s/dt = (q_s - G_ss T_s - G_sa T_a - G_sf T_f - ΣQ_s,nonlinear)/C_s

# 인자
- `dx`: 온도 미분 저장소 [K/s].
- `block`: 조립한 열회로망 블록.
- `x`: 상태 온도 [K].
- `u`: 부품별 열유량 [W] 또는 온도 [K] 입력.
- `t`: 시각 [s].

대수 방정식의 특이 행렬 오류는 `ArgumentError`로 전달한다.
"""
function derivatives!(dx, block::ThermalNetworkBlock, x, u, t)
    return derivatives!(dx, block, x, u, t, simulation_workspace(block))
end

function derivatives!(dx, block::ThermalNetworkBlock, x, u, t, workspace::ThermalWorkspace)
    temperature_K, heat_flow_W = thermal_values!(workspace, block, x, u)
    # 상태 절점 열원 q_s에서 전도 유출량을 뺀다.
    net_heat_W = workspace.net_heat_W
    for (index, node) in enumerate(block.state_nodes)
        net_heat_W[index] = heat_flow_W[node]
    end
    subtract_product!(net_heat_W, block.conductance_ss_W_K, x)
    subtract_product!(net_heat_W, block.conductance_sa_W_K, workspace.algebraic_temperature_K)
    subtract_product!(net_heat_W, block.conductance_sf_W_K, workspace.fixed_temperature_K)
    # 복사 부품이 있으면 비선형 유출량도 뺀다.
    if !isempty(block.nonlinear_components)
        outflow_W = nonlinear_outflow_W(block, temperature_K)
        for (index, node) in enumerate(block.state_nodes)
            net_heat_W[index] -= outflow_W[node]
        end
    end
    # 순열량을 열용량으로 나눠 온도 변화율을 구한다.
    for i in eachindex(dx)
        dx[i] = net_heat_W[i] / block.capacity_J_K[i]
    end
    return nothing
end

"""
    outputs!(y, block::ThermalNetworkBlock, x, u, t)

등록 순서로 온도 [K] 또는 열유량 [W] 출력을 쓴다.
마지막 인자로 `simulation_workspace(block)`의 결과를 넘기면 온도와 열유량 배열을 재사용한다.

    y_temperature = T_node
    y_heat = Q_ab(T_a, T_b)

# 인자
- `y`: 출력 종류별 [K] 또는 [W] 저장소.
- `block`: 조립한 열회로망 블록.
- `x`: 상태 온도 [K].
- `u`: 부품별 열유량 [W] 또는 온도 [K] 입력.
- `t`: 시각 [s].

대수 방정식이 필요하면 먼저 풀며 특이 행렬은 `ArgumentError`를 발생시킨다.
"""
function outputs!(y, block::ThermalNetworkBlock, x, u, t)
    return outputs!(y, block, x, u, t, simulation_workspace(block))
end

function outputs!(y, block::ThermalNetworkBlock, x, u, t, workspace::ThermalWorkspace)
    if !has_direct_feedthrough(block) && n_inputs(block) > 0
        # 피드백의 현재 입력이 아직 없어도 상태 온도는 이미 정해져 있다.
        for (port, output) in enumerate(block.network.outputs)
            y[port] = state_output_value(output, block, x)
        end
        return nothing
    end
    temperature_K, _ = thermal_values!(workspace, block, x, u)
    for (port, output) in enumerate(block.network.outputs)
        y[port] = thermal_output_value(output, block, temperature_K)
    end
    return nothing
end

function state_output_value(output::TemperatureOutput, block, x)
    return x[block.state_index[output.node]]
end

function thermal_output_value(output::TemperatureOutput, block, temperature_K)
    # y = T_node를 등록한 절점에서 읽는다.
    return temperature_K[output.node]
end

function thermal_output_value(output::HeatFlowOutput, block, temperature_K)
    # 첫째 절점에서 둘째 절점으로 나가는 열유량을 부품의 식으로 계산한다.
    connection = block.network.connections[output.component]
    first_temperature_K = temperature_K[connection.nodes[1]]
    second_temperature_K = temperature_K[connection.nodes[2]]
    return heat_flow(connection.component, first_temperature_K, second_temperature_K)
end
