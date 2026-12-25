# 묶음 내부의 입력 신호를 미지수로 두고 출력과 일치하도록 푼다.

import NuriCore

mutable struct AlgebraicLoop
    blocks::Vector{Int}
    tearing_inputs::Vector{Tuple{Int, Int}}
    external_inputs::Vector{Tuple{Int, Int}}
    last_values::Vector{Float64}    # 마지막으로 푼 미지수. 다음 풀이의 시작값이다.
    jacobian::Union{Nothing, Matrix{Float64}}    # 앞 풀이의 차분 야코비안. 다음 풀이에 다시 쓴다.
end

"상태만으로 정해지는 출력을 먼저 구하는 실행 단계. `block`은 블록 번호다."
struct StateOutputs
    block::Int
end

function AlgebraicLoop(system::BlockSystem, group::Vector{Int}, known_outputs=())
    tearing_inputs = Tuple{Int, Int}[]
    external_inputs = Tuple{Int, Int}[]
    # 묶음의 블록 순서와 각 블록의 포트 번호 순서가 미지수의 순서를 정한다.
    for i in group
        for port in 1:n_inputs(system.blocks[i])
            input = (i, port)
            source = system.connections[input]
            if source[1] in group && source ∉ known_outputs
                push!(tearing_inputs, input)
            else
                push!(external_inputs, input)
            end
        end
    end
    return AlgebraicLoop(group, tearing_inputs, external_inputs, zeros(length(tearing_inputs)), nothing)
end

function evaluate_loop_outputs!(context, loop, state, t, tearing_values)
    # 외부 신호는 앞선 묶음의 출력에서, 내부 신호는 현재 미지수에서 읽는다.
    for (i, port) in loop.external_inputs
        source_index, source_port = context.input_sources[i][port]
        context.u[i][port] = context.y[source_index][source_port]
    end
    for (index, (i, port)) in enumerate(loop.tearing_inputs)
        context.u[i][port] = tearing_values[index]
    end
    for i in loop.blocks
        simulation_output!(context.y[i], context.system.blocks[i], view(state, context.ranges[i]),
            context.u[i], t, context.internal_states[i], context.workspaces[i])
    end
    return nothing
end

is_loop_failure(exception) = exception isa Union{NuriCore.ConvergenceError, ArgumentError}

# 묶음 안 블록들이 주는 출력의 어림값을 미지수의 순서로 모은다.
# 입력이 적은 블록부터 어림값을 입력으로 넣고 한 번씩 푼다. 제어 신호를 먼저 정하면 그 신호를 받는 큰 회로가 풀리기 쉽다.
# 풀리지 않는 블록은 입력을 1/4씩 줄여 풀리는 입력을 찾는다 (예: 고압 탱크의 밸브를 조금만 연다). 그래도 풀리지 않으면
# 어림값을 그대로 쓴다. 줄인 입력은 고리의 반복이 맞는 값으로 바꾼다.
function loop_starting_values(context, loop, state, t)
    # 먼저 구한 상태 출력이 저장소에 있으므로 끝나면 되돌린다.
    saved = [copy(context.y[i]) for i in loop.blocks]
    for i in loop.blocks
        fill!(context.y[i], 0.0)
        starting_outputs!(context.y[i], context.system.blocks[i], view(state, context.ranges[i]), context.u[i], t)
    end
    reduced = Int[]
    for i in sort(loop.blocks; by=i -> n_inputs(context.system.blocks[i]))
        for (port, (source_index, source_port)) in enumerate(context.input_sources[i])
            context.u[i][port] = context.y[source_index][source_port]
        end
        shrink_to_solvable_inputs!(context, i, state, t) && push!(reduced, i)
    end
    start = map(loop.tearing_inputs) do (i, port)
        source_index, source_port = context.input_sources[i][port]
        value = i in reduced ? context.u[i][port] : context.y[source_index][source_port]
        return isfinite(value) ? value : 0.0
    end
    foreach((i, values) -> copyto!(context.y[i], values), loop.blocks, saved)
    return start
end

const INPUT_REDUCTIONS = 9

# 블록 i를 지금 입력에서 풀어 출력을 쓴다. 풀리지 않으면 입력 전체를 1/4씩 줄인다. 줄인 입력에서 풀렸으면 `true`다.
function shrink_to_solvable_inputs!(context, i, state, t)
    rough = copy(context.y[i])
    full_input = copy(context.u[i])
    for reduction in 0:INPUT_REDUCTIONS
        context.u[i] .= full_input ./ 4.0^reduction
        try
            simulation_output!(context.y[i], context.system.blocks[i], view(state, context.ranges[i]),
                context.u[i], t, context.internal_states[i], context.workspaces[i])
            if all(isfinite, context.y[i])
                return reduction > 0
            end
        catch exception
            is_loop_failure(exception) || rethrow()
        end
    end
    copyto!(context.u[i], full_input)
    copyto!(context.y[i], rough)
    return false
end

const REUSED_JACOBIAN_ITERATIONS = 8

"""
    solve_with_last_jacobian!(loop, loop_residual) -> Union{Nothing, Vector{Float64}}

앞 풀이의 야코비안 J로 J Δ = −r(z)를 반복해 푼다. 반복마다 Broyden 식으로 J를 고친다.

    J ← J + (Δr − J Δ) Δᵀ / (Δᵀ Δ)

차분 야코비안은 미지수마다 묶음을 한 번씩 풀어야 하므로 이웃한 시각에서는 이 방법이 훨씬 빠르다.
보정량이 반복마다 절반 아래로 줄지 않으면 `nothing`을 준다. 그때는 부른 쪽이 새 야코비안으로 푼다.
수렴 기준은 `NuriCore.NewtonSolver`와 같다.
"""
function solve_with_last_jacobian!(loop, loop_residual)
    if loop.jacobian === nothing
        return nothing
    end
    solver = NuriCore.NewtonSolver()
    z = copy(loop.last_values)
    J = loop.jacobian
    # 실패하면 고친 J를 남기지 않는다.
    loop.jacobian = nothing
    last_size = Inf
    try
        r = loop_residual(z)
        for _ in 1:REUSED_JACOBIAN_ITERATIONS
            if !all(isfinite, r)
                return nothing
            end
            step = NuriCore.solve_dense(J, -r)
            z += step
            step_size = maximum(abs, step; init=0.0)
            if step_size <= solver.absolute_tolerance + solver.relative_tolerance * maximum(abs, z; init=0.0)
                loop.jacobian = J
                return z
            elseif !isfinite(step_size) || step_size >= last_size / 2
                return nothing
            end
            last_size = step_size
            next_residual = loop_residual(z)
            J += (next_residual - r - J * step) * step' / sum(abs2, step)
            r = next_residual
        end
    catch exception
        is_loop_failure(exception) || rethrow()
    end
    return nothing
end

function solve_algebraic_loop!(context, loop, state, t)
    function loop_residual(tearing_values)
        evaluate_loop_outputs!(context, loop, state, t, tearing_values)
        # 각 잔차는 그 입력에 가정한 값 z와 방금 계산한 원천 출력 s(z)의 차이다.
        residual_values = similar(tearing_values)
        for (index, (i, port)) in enumerate(loop.tearing_inputs)
            source_index, source_port = context.input_sources[i][port]
            residual_values[index] = tearing_values[index] - context.y[source_index][source_port]
        end
        return residual_values
    end

    # Newton은 반복마다 residual(z)를 먼저 계산하고 같은 z로 jacobian(z)를 부른다.
    # 마지막으로 계산한 점과 잔차를 기억해 두고, 같은 점이면 차분의 기준값으로 재사용한다.
    # 다른 점이면 기준 잔차를 다시 계산하므로 호출 순서가 바뀌어도 야코비안은 맞다.
    last_tearing_values = Ref{Vector{Float64}}(Float64[])
    last_residual = Ref{Vector{Float64}}(Float64[])
    function residual(tearing_values)
        values = try
            loop_residual(tearing_values)
        catch exception
            # 시작점은 풀렸는데 시험점이 풀리지 않으면 선 탐색이 걸음을 줄이게 한다.
            if isempty(last_residual[]) || !is_loop_failure(exception)
                rethrow()
            end
            return fill(NaN, length(tearing_values))
        end
        last_tearing_values[] = copy(tearing_values)
        last_residual[] = values
        return values
    end
    function jacobian(tearing_values)
        if tearing_values != last_tearing_values[]
            residual(tearing_values)
        end
        loop.jacobian = NuriCore.finite_difference_jacobian(loop_residual, tearing_values, last_residual[])
        return loop.jacobian
    end

    function solve_from(initial_values)
        last_residual[] = Float64[]
        return NuriCore.solve_nonlinear(NuriCore.NewtonSolver(), residual, jacobian, initial_values)
    end
    solution = solve_with_last_jacobian!(loop, loop_residual)
    if solution !== nothing
        copyto!(loop.last_values, solution)
        evaluate_loop_outputs!(context, loop, state, t, solution)
        return nothing
    end

    # 마지막 해, 0, 블록이 주는 어림값의 차례로 시작한다.
    solution = try
        try
            solve_from(copy(loop.last_values))
        catch exception
            is_loop_failure(exception) || rethrow()
            try
                all(iszero, loop.last_values) && throw(exception)
                solve_from(zeros(length(loop.last_values)))
            catch second_exception
                is_loop_failure(second_exception) || rethrow()
                start = loop_starting_values(context, loop, state, t)
                all(iszero, start) && throw(exception)
                solve_from(start)
            end
        end
    catch exception
        # 큰 시스템에서도 어느 루프가 실패했는지 알 수 있도록 루프 블록 이름을 붙인다.
        names = join(context.system.names[loop.blocks], ", ")
        if exception isa NuriCore.ConvergenceError
            throw(NuriCore.ConvergenceError("algebraic loop $names: $(exception.msg)"))
        end
        # 특이 야코비안, 유한하지 않은 잔차, 루프 블록 안의 입력 오류가 여기에 해당한다.
        if exception isa ArgumentError
            throw(ArgumentError("algebraic loop $names: $(exception.msg)"))
        end
        rethrow()
    end

    copyto!(loop.last_values, solution.x)
    # 차분 시험점이 남긴 입출력을 수렴한 미지수에 해당하는 값으로 덮어쓴다.
    evaluate_loop_outputs!(context, loop, state, t, solution.x)
    return nothing
end
