# 묶음 내부의 입력 신호를 미지수로 두고 출력과 일치하도록 푼다.

import NuriCore

struct AlgebraicLoop
    blocks::Vector{Int}
    tearing_inputs::Vector{Tuple{Int, Int}}
    external_inputs::Vector{Tuple{Int, Int}}
end

function AlgebraicLoop(system::BlockSystem, group::Vector{Int})
    tearing_inputs = Tuple{Int, Int}[]
    external_inputs = Tuple{Int, Int}[]
    # 묶음의 블록 순서와 각 블록의 포트 번호 순서가 미지수의 순서를 정한다.
    for i in group
        for port in 1:n_inputs(system.blocks[i])
            input = (i, port)
            source_index = system.connections[input][1]
            if source_index in group
                push!(tearing_inputs, input)
            else
                push!(external_inputs, input)
            end
        end
    end
    return AlgebraicLoop(group, tearing_inputs, external_inputs)
end

function evaluate_loop_outputs!(system, loop, ranges, y, u, state, t, internal_states, tearing_values)
    # 외부 신호는 앞선 묶음의 출력에서, 내부 신호는 현재 미지수에서 읽는다.
    for input in loop.external_inputs
        i, port = input
        source_index, source_port = system.connections[input]
        u[i][port] = y[source_index][source_port]
    end
    for (index, (i, port)) in enumerate(loop.tearing_inputs)
        u[i][port] = tearing_values[index]
    end
    for i in loop.blocks
        simulation_output!(y[i], system.blocks[i], view(state, ranges[i]), u[i], t, internal_states[i])
    end
    return nothing
end

function solve_algebraic_loop!(system, loop, ranges, y, u, state, t, internal_states)
    function loop_residual(tearing_values)
        evaluate_loop_outputs!(system, loop, ranges, y, u, state, t, internal_states, tearing_values)
        # 각 잔차는 그 입력에 가정한 값 z와 방금 계산한 원천 출력 s(z)의 차이다.
        residual_values = similar(tearing_values)
        for (index, input) in enumerate(loop.tearing_inputs)
            source_index, source_port = system.connections[input]
            residual_values[index] = tearing_values[index] - y[source_index][source_port]
        end
        return residual_values
    end

    # Newton은 반복마다 residual(z)를 먼저 계산하고 같은 z로 jacobian(z)를 부른다.
    # 마지막으로 계산한 점과 잔차를 기억해 두고, 같은 점이면 차분의 기준값으로 재사용한다.
    # 다른 점이면 기준 잔차를 다시 계산하므로 호출 순서가 바뀌어도 야코비안은 맞다.
    last_tearing_values = Ref{Vector{Float64}}(Float64[])
    last_residual = Ref{Vector{Float64}}(Float64[])
    function residual(tearing_values)
        values = loop_residual(tearing_values)
        last_tearing_values[] = copy(tearing_values)
        last_residual[] = values
        return values
    end
    function jacobian(tearing_values)
        if tearing_values != last_tearing_values[]
            residual(tearing_values)
        end
        return NuriCore.finite_difference_jacobian(loop_residual, tearing_values, last_residual[])
    end

    initial_values = zeros(length(loop.tearing_inputs))
    solution = try
        NuriCore.solve_nonlinear(NuriCore.NewtonSolver(), residual, jacobian, initial_values)
    catch exception
        if exception isa NuriCore.ConvergenceError
            names = join(system.names[loop.blocks], ", ")
            throw(NuriCore.ConvergenceError("algebraic loop $names: $(exception.msg)"))
        end
        # 밀집 소거법은 피벗이 0일 때 이 메시지로 특이 행렬을 알린다.
        if exception isa ArgumentError && startswith(exception.msg, "singular matrix at pivot column ")
            names = join(system.names[loop.blocks], ", ")
            throw(ArgumentError("algebraic loop $names: $(exception.msg)"))
        end
        rethrow()
    end

    # 차분 시험점이 남긴 입출력을 수렴한 미지수에 해당하는 값으로 덮어쓴다.
    evaluate_loop_outputs!(system, loop, ranges, y, u, state, t, internal_states, solution.x)
    return nothing
end
