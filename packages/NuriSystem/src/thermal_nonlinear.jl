# 비선형 열수지는 유출에서 유입을 뺀 잔차와 그 정확한 미분으로 푼다.

function nonlinear_outflow_W(block, temperature_K)
    outflow_W = zeros(length(temperature_K))
    for connection in block.nonlinear_components
        first_node = connection.nodes[1]
        second_node = connection.nodes[2]
        component_flow_W = heat_flow(connection.component,
            temperature_K[first_node], temperature_K[second_node])
        # 같은 열유량이 첫째 절점에서는 나가고 둘째 절점에서는 들어온다.
        outflow_W[first_node] += component_flow_W
        outflow_W[second_node] -= component_flow_W
    end
    return outflow_W
end

function thermal_algebraic_residual(block, known_temperature_K, right_hand_side_W,
                                    algebraic_temperature_K)
    temperature_K = copy(known_temperature_K)
    temperature_K[block.algebraic_nodes] = algebraic_temperature_K
    # b_a - G_aa T_a의 부호를 뒤집고 비선형 유출량을 더한다.
    residual_W = copy(right_hand_side_W)
    subtract_product!(residual_W, block.conductance_aa_W_K, algebraic_temperature_K)
    outflow_W = nonlinear_outflow_W(block, temperature_K)
    for (index, node) in enumerate(block.algebraic_nodes)
        residual_W[index] = outflow_W[node] - residual_W[index]
    end
    return residual_W
end

function thermal_algebraic_jacobian(block, known_temperature_K, algebraic_temperature_K)
    temperature_K = copy(known_temperature_K)
    temperature_K[block.algebraic_nodes] = algebraic_temperature_K
    jacobian_W_K = Matrix(block.conductance_aa_W_K)
    for connection in block.nonlinear_components
        first_node = connection.nodes[1]
        second_node = connection.nodes[2]
        first_index = findfirst(==(first_node), block.algebraic_nodes)
        second_index = findfirst(==(second_node), block.algebraic_nodes)
        first_derivative_W_K, second_derivative_W_K = heat_flow_derivatives(
            connection.component, temperature_K[first_node], temperature_K[second_node])
        # 첫째 절점의 잔차에는 +Q, 둘째 절점에는 -Q가 들어가므로 행의 부호가 반대다.
        if !isnothing(first_index)
            jacobian_W_K[first_index, first_index] += first_derivative_W_K
            if !isnothing(second_index)
                jacobian_W_K[first_index, second_index] += second_derivative_W_K
            end
        end
        if !isnothing(second_index)
            if !isnothing(first_index)
                jacobian_W_K[second_index, first_index] -= first_derivative_W_K
            end
            jacobian_W_K[second_index, second_index] -= second_derivative_W_K
        end
    end
    return jacobian_W_K
end

function solve_thermal_algebraic(block, temperature_K, right_hand_side_W)
    # 호출 시점의 알려진 온도만 평균하여 시뮬레이션 이력과 무관한 초기값을 만든다.
    known_nodes = [block.state_nodes; block.fixed_nodes]
    reference_temperature_K = sum(temperature_K[known_nodes]) / length(known_nodes)
    if reference_temperature_K <= 0
        throw(ArgumentError("nonlinear thermal network needs a positive mean known temperature"))
    end
    initial_temperature_K = fill(reference_temperature_K, length(block.algebraic_nodes))
    residual = trial_temperature_K -> thermal_algebraic_residual(
        block, temperature_K, right_hand_side_W, trial_temperature_K)
    jacobian = trial_temperature_K -> thermal_algebraic_jacobian(
        block, temperature_K, trial_temperature_K)
    admissible = trial_temperature_K -> all(temperature -> temperature > 0, trial_temperature_K)
    solution = NuriCore.solve_nonlinear(block.nonlinear_solver, residual, jacobian,
        initial_temperature_K; admissible)
    return solution.x
end
