# 열수지와 열유량 출력에서 참조할 수 있는 상태와 포트를 찾는다.

function thermal_temperature_dependencies(block::ThermalNetworkBlock)
    node_count = length(block.network.nodes)
    # 의존성이 없는 절점들은 읽기 전용 빈 목록을 공유한다.
    empty_columns = Int[]
    state_rows = fill(empty_columns, node_count)
    input_rows = fill(empty_columns, node_count)
    heat_inputs = fill(empty_columns, node_count)
    for (index, node) in enumerate(block.state_nodes)
        state_rows[node] = [index]
    end
    for (port, node) in enumerate(block.input_nodes)
        if block.input_is_temperature[port]
            input_rows[node] = [port]
        else
            if isempty(heat_inputs[node])
                heat_inputs[node] = Int[]
            end
            push!(heat_inputs[node], port)
        end
    end
    if !isempty(block.algebraic_nodes)
        add_algebraic_dependencies!(state_rows, input_rows, heat_inputs, block)
    end
    return state_rows, input_rows, heat_inputs
end

function add_algebraic_dependencies!(state_rows, input_rows, heat_inputs, block)
    is_algebraic = falses(length(state_rows))
    is_algebraic[block.algebraic_nodes] .= true
    visited = falses(length(state_rows))
    component = Int[]
    for start in block.algebraic_nodes
        if visited[start]
            continue
        end
        empty!(component)
        push!(component, start)
        visited[start] = true
        component_states = Int[]
        component_inputs = Int[]
        # 대수 절점만 따라가며 같은 연립 열수지에 들어가는 절점을 모은다.
        cursor = 1
        while cursor <= length(component)
            node = component[cursor]
            append!(component_inputs, heat_inputs[node])
            for neighbor in block.adjacency[node]
                if is_algebraic[neighbor]
                    if !visited[neighbor]
                        visited[neighbor] = true
                        push!(component, neighbor)
                    end
                else
                    # 경계의 알려진 온도가 이 성분의 우변에 들어간다.
                    append!(component_states, state_rows[neighbor])
                    append!(component_inputs, input_rows[neighbor])
                end
            end
            cursor += 1
        end
        sort!(unique!(component_states))
        sort!(unique!(component_inputs))
        for node in component
            state_rows[node] = component_states
            input_rows[node] = component_inputs
        end
    end
    return nothing
end

function derivative_dependencies(block::ThermalNetworkBlock)
    node_states, node_inputs, heat_inputs = thermal_temperature_dependencies(block)
    state_rows = Vector{Int}[]
    input_rows = Vector{Int}[]
    sizehint!(state_rows, n_states(block))
    sizehint!(input_rows, n_states(block))
    for node in block.state_nodes
        # 순열량은 자기 온도, 열량 입력, 전도·복사 상대 절점의 온도를 읽는다.
        state_columns = copy(node_states[node])
        input_columns = copy(heat_inputs[node])
        for neighbor in block.adjacency[node]
            append!(state_columns, node_states[neighbor])
            append!(input_columns, node_inputs[neighbor])
        end
        push!(state_rows, sort!(unique!(state_columns)))
        push!(input_rows, sort!(unique!(input_columns)))
    end
    return state_rows, input_rows
end

function output_dependencies(block::ThermalNetworkBlock)
    node_states, node_inputs, _ = thermal_temperature_dependencies(block)
    state_rows = Vector{Int}[]
    input_rows = Vector{Int}[]
    sizehint!(state_rows, n_outputs(block))
    sizehint!(input_rows, n_outputs(block))
    for output in block.network.outputs
        state_columns, input_columns = thermal_output_dependencies(output, block, node_states, node_inputs)
        push!(state_rows, state_columns)
        push!(input_rows, input_columns)
    end
    return state_rows, input_rows
end

function thermal_output_dependencies(output::TemperatureOutput, block, node_states, node_inputs)
    return copy(node_states[output.node]), copy(node_inputs[output.node])
end

function thermal_output_dependencies(output::HeatFlowOutput, block, node_states, node_inputs)
    # Q_ab(T_a, T_b)는 양쪽 절점 온도의 의존 구조를 합친다.
    first_node, second_node = block.network.connections[output.component].nodes
    state_columns = union(node_states[first_node], node_states[second_node])
    input_columns = union(node_inputs[first_node], node_inputs[second_node])
    return sort!(state_columns), sort!(input_columns)
end
