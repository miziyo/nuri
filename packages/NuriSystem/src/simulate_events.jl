# 블록의 감시 함수와 재설정을 중앙 이벤트 적분기에 연결한다.

function system_event_layout(system)
    entries = Tuple{Int, Int}[]
    ranges = Tuple{Int, UnitRange{Int}}[]
    directions = Int[]
    terminal = Bool[]
    for (i, block) in enumerate(system.blocks)
        count = n_events(block)
        if count == 0
            continue
        end
        start = length(entries) + 1
        for index in 1:count
            push!(entries, (i, index))
        end
        push!(ranges, (i, start:length(entries)))
        append!(directions, event_directions(block))
        append!(terminal, event_terminal(block))
    end
    return entries, ranges, directions, terminal
end

group_blocks(i::Int) = (i,)
# 이 블록의 나머지 출력은 뒤의 다른 단계가 구한다.
group_blocks(::StateOutputs) = ()
group_blocks(loop::AlgebraicLoop) = loop.blocks

"""
    guard_output_steps(rhs, ranges) -> Vector{Tuple{Int, Int}}

감시 함수를 셀 때 평가할 출력의 순서. 사건이 있는 블록 (`ranges`)의 출력과, 그 입력을 정하는 앞쪽 블록의 출력만 들어 있다.
사건 하나를 찾으려면 감시 함수를 수십 번 세므로, 관계없는 회로망까지 풀면 사건이 많은 모델에서 시간의 대부분을 쓴다.
"""
function guard_output_steps(rhs, ranges)
    group_of = zeros(Int, length(rhs.system.blocks))
    for (number, group) in enumerate(rhs.groups), i in group_blocks(group)
        group_of[i] = number
    end
    # 상태만 읽는 출력은 싸고, 뒤의 단계가 그 값을 읽으므로 늘 구한다.
    needed = [group isa StateOutputs for group in rhs.groups]
    waiting = Int[]
    function need_sources!(i)
        for (source, _) in rhs.input_sources[i]
            number = group_of[source]
            if !needed[number]
                needed[number] = true
                push!(waiting, number)
            end
        end
    end
    for (i, _) in ranges
        needed[group_of[i]] = true
        # 감시 함수는 출력과 달리 모든 입력을 읽을 수 있다.
        need_sources!(i)
        push!(waiting, group_of[i])
    end
    while !isempty(waiting)
        for i in group_blocks(rhs.groups[pop!(waiting)])
            if has_direct_feedthrough(rhs.system.blocks[i])
                need_sources!(i)
            end
        end
    end
    return rhs.all_steps[needed]
end

function refresh_event_modes!(rhs, ranges, state, t)
    evaluate_all_outputs!(rhs, state, t)
    for (i, _) in ranges
        inputs!(rhs.input_sources, rhs.y, rhs.u, i)
        refresh_mode!(rhs.internal_states[i], rhs.system.blocks[i], view(state, rhs.ranges[i]), rhs.u[i], t)
    end
    return nothing
end

# 사건 뒤에는 앞 블록 (예: 스위치)의 모드가 바뀌어 뒤 블록 (예: 회로망)의 입력이 달라질 수 있다.
# 뒤 블록이 옛 입력으로 모드를 정하면 이미 넘은 문턱을 사건으로 찾지 못한다 (압력이 0인데 잠긴 채인 클러치).
# 그래서 입력이 달라진 블록의 모드만 다시 정한다. 반올림 크기의 차이는 달라진 것으로 보지 않는다.
const EVENT_MODE_PASSES = 20
const SAME_INPUT_TOLERANCE = 1e-9

# `seen_inputs`는 사건 앞의 입력이다 (`event_inputs`).
function settle_event_modes!(rhs, ranges, state, t, seen_inputs)
    for pass in 1:EVENT_MODE_PASSES
        evaluate_all_outputs!(rhs, state, t)
        changed = false
        for (seen, (i, _)) in zip(seen_inputs, ranges)
            inputs!(rhs.input_sources, rhs.y, rhs.u, i)
            mode, block, block_state = rhs.internal_states[i], rhs.system.blocks[i], view(state, rhs.ranges[i])
            if !all(pair -> isapprox(pair...; rtol=SAME_INPUT_TOLERANCE, atol=SAME_INPUT_TOLERANCE), zip(seen, rhs.u[i]))
                copyto!(seen, rhs.u[i])
                jump_mode!(mode, block, block_state, rhs.u[i], t)
                changed = true
            elseif pass == 1
                # 상태를 바꾼 사건은 입력이 그대로여도 모드를 바꿀 수 있다.
                refresh_mode!(mode, block, block_state, rhs.u[i], t)
                changed = true
            end
        end
        if !changed
            break
        end
    end
    return nothing
end

# 사건이 있는 블록들의 지금 입력을 복사한다. 출력을 센 뒤에 부른다.
function event_inputs(rhs, ranges)
    return map(ranges) do (i, _)
        inputs!(rhs.input_sources, rhs.y, rhs.u, i)
        return copy(rhs.u[i])
    end
end

function check_event_edges!(rhs, ranges, state, t, event_log)
    system = rhs.system
    for iteration in 1:100
        evaluate_all_outputs!(rhs, state, t)
        seen_inputs = event_inputs(rhs, ranges)
        changed = false
        for (i, _) in ranges
            block = system.blocks[i]
            inputs!(rhs.input_sources, rhs.y, rhs.u, i)
            if after_events!(view(state, rhs.ranges[i]), block, rhs.u[i], t, rhs.internal_states[i])
                # 출력 저장소에는 이 블록의 동작 전 값이 남아 있다.
                push!(event_log, SimulationEvent(t, system.names[i], edge_event_index(block),
                    true, copy_event_outputs(rhs)))
                changed = true
                evaluate_all_outputs!(rhs, state, t)
            end
        end
        if !changed
            return nothing
        end
        settle_event_modes!(rhs, ranges, state, t, seen_inputs)
    end
    throw(NuriCore.ConvergenceError("edge events did not settle at t = $t"))
end

# 시작점에서 세 걸음 뒤의 상태를 `state_probe`에, 그 점의 출력을 rhs.y에 쓰고 탐침 시각 [s]을 돌려준다.
# 시간 상수가 δ보다 훨씬 짧으면 탐침점이 물리 범위를 벗어나 대수 풀이가 실패한다. 그러면 δ를 1/10로 줄인다.
function probe_start_state!(state_probe, rhs, state, t, delta_s)
    dx = similar(state)
    for reduction in 0:NuriODE.TRIAL_REDUCTIONS
        copyto!(state_probe, state)
        try
            # 한 걸음은 1차 도함수가 0인 시작(인덕터 뒤 다이오드 전압 ∝ t²)을
            # 0으로 본다. 현재 모드를 고정한 세 걸음은 3차 항까지 탐침한다.
            for i in 0:2
                rhs(dx, state_probe, t + i * delta_s)
                state_probe .+= delta_s .* dx
            end
            evaluate_all_outputs!(rhs, state_probe, t + 3 * delta_s)
            break
        catch exception
            if reduction == NuriODE.TRIAL_REDUCTIONS || !isa(exception, NuriCore.ConvergenceError)
                rethrow()
            end
        end
        delta_s /= 10
    end
    return t + 3 * delta_s
end

# 모드가 바뀌면 회로망의 답과 블록의 입력도 바뀐다 (예: 흩어진 점의 표가 압축기의 유량을 정하는 고리).
# 그래서 출력이 더 바뀌지 않을 때까지 되풀이한다. 두 모드를 오가면 마지막 모드에서 시작한다.
const START_MODE_PASSES = 20

function settle_start_modes!(rhs, ranges, state, t)
    outputs_before = nothing
    for _ in 1:START_MODE_PASSES
        refresh_event_modes!(rhs, ranges, state, t)
        evaluate_all_outputs!(rhs, state, t)
        outputs = copy_event_outputs(rhs)
        if isequal(outputs, outputs_before)
            break
        end
        outputs_before = outputs
    end
    return nothing
end

function start_event_modes!(rhs, ranges, state, t, t_end)
    # 상류 블록의 초기 모드가 맞아야 탐침점의 입력도 올바르다.
    settle_start_modes!(rhs, ranges, state, t)
    state_probe = copy(state)
    t_probe = probe_start_state!(state_probe, rhs, state, t, 1e-9 * (t_end - t))
    probe_inputs = Vector{Float64}[]
    for i in eachindex(rhs.system.blocks)
        inputs!(rhs.input_sources, rhs.y, rhs.u, i)
        push!(probe_inputs, copy(rhs.u[i]))
    end
    evaluate_all_outputs!(rhs, state, t)
    for (i, _) in ranges
        inputs!(rhs.input_sources, rhs.y, rhs.u, i)
        start_mode!(rhs.internal_states[i], rhs.system.blocks[i], view(state, rhs.ranges[i]),
            rhs.u[i], t, view(state_probe, rhs.ranges[i]), probe_inputs[i], t_probe)
    end
    return nothing
end

function event_ode_problem(method::Union{BDF, NDF}, rhs, x, times; clock=identity)
    pattern = system_jacobian_pattern(rhs.system, rhs.groups, rhs.ranges, rhs.input_sources)
    return NuriODE.ODEProblem(clocked_rhs(rhs, clock), x, (first(times), last(times));
        jacobian_pattern=pattern, state_constraints=SystemStateConstraints(rhs))
end

function event_ode_problem(method::DormandPrince, rhs, x, times; clock=identity)
    return NuriODE.ODEProblem(clocked_rhs(rhs, clock), x, (first(times), last(times)))
end

clocked_rhs(rhs, ::typeof(identity)) = rhs
clocked_rhs(rhs, clock) = ClockedRHS(rhs, clock)

"적분기의 시각 t를 `clock(t)`로 바꾸어 우변을 구한다."
struct ClockedRHS{RHS, Clock}
    rhs::RHS
    clock::Clock
end

(clocked::ClockedRHS)(dx, state, t) = clocked.rhs(dx, state, clocked.clock(t))
NuriODE.start_linearization!(clocked::ClockedRHS) = NuriODE.start_linearization!(clocked.rhs)
NuriODE.finish_linearization!(clocked::ClockedRHS) = NuriODE.finish_linearization!(clocked.rhs)

function copy_event_outputs(rhs)
    return Dict(name => copy(values) for (name, values) in zip(rhs.system.names, rhs.y))
end

"""
    event_simulation_method(system, method, t_end)

사건이 있는 시스템을 풀 적분법을 정한다. 걸음 상한 hₘₐₓ [s]의 규칙은 다음과 같다.

    사용자가 hₘₐₓ를 주지 않은 DormandPrince, BDF, NDF: hₘₐₓ = min(블록 상한, t_end/50)
    사용자가 hₘₐₓ를 준 DormandPrince, BDF, NDF:         hₘₐₓ = min(사용자 값, 블록 상한)
    Euler, Heun, RK4:                                     바꾸지 않는다

블록 상한은 `block_maximum_step_s`의 최솟값이다 (지연 τ, 추정기 길이 T 등. 없으면 Inf).
이유 (결함 D4): 상태가 거의 변하지 않는 동안 오차 추정이 0에 가까워 걸음이 한없이 커진다.
입력에만 기대는 감시 함수 g(t)가 한 걸음 안에서 0을 두 번 지나면 걸음 양 끝의 g가 같은
부호라 사건을 놓친다. Simulink 가변 간격 풀이기의 기본 최대 걸음 (auto = (t_end − 0)/50)과
같은 값 t_end/50 [s]으로 이를 막는다. 사용자가 최대 걸음을 주면 Simulink에서 MaxStep이
auto를 대신하는 것처럼 t_end/50을 더하지 않는다.

`t_end`는 종료 시각 [s]이다. 사건이 없는 시스템의 풀이 (`simulate`의 사건 없는 경로)는
이 함수를 쓰지 않는다.
"""
function event_simulation_method(system, method, t_end)
    # 사용자가 준 값은 history_simulation_method가 블록 상한과 합치기 전에 읽는다.
    user_maximum_step_s = Inf
    if method isa Union{DormandPrince, BDF, NDF}
        user_maximum_step_s = method.maximum_step_s
    end
    method = history_simulation_method(system, method)
    # 고정 간격 적분법(Euler, Heun, RK4)은 걸음 상한이 없으므로 바꾸지 않는다.
    variable_step = method isa Union{DormandPrince, BDF, NDF}
    if !variable_step
        return method
    end
    if isfinite(user_maximum_step_s)
        return method
    end
    # 사용자 값이 없으면 지금까지의 상한 (블록 상한 또는 Inf)과 t_end/50 중 작은 값을 쓴다.
    default_maximum_step_s = Float64(t_end) / 50
    return NuriODE.with_maximum_step(method, default_maximum_step_s)
end

function simulate_events(system, method; t_end, n_steps, steady_start=false)
    # 사건이 있는 시스템의 기본 최대 걸음은 t_end/50이다 (Simulink 기본값, 결함 D4).
    # 사용자가 최대 걸음을 주면 min(사용자 값, 블록 상한)을 그대로 쓴다.
    method = event_simulation_method(system, method, t_end)
    if method isa Union{Euler, Heun, RK4}
        if steady_start
            throw(ArgumentError("steady_start with state events needs method dopri5, bdf or ndf"))
        end
        return simulate_fixed_events(system, method; t_end, n_steps)
    end
    if !isa(method, Union{DormandPrince, BDF, NDF})
        throw(ArgumentError("state events need method dopri5, bdf, ndf, euler, heun or rk4"))
    end
    if any(block -> block isa CoSimulationBlock, system.blocks)
        throw(ArgumentError("state events cannot be combined with co-simulation blocks"))
    end
    rhs, x = prepare_simulation(system)
    _, ranges, _, _ = system_event_layout(system)
    initialize_from_inputs!(rhs, x, 0.0, ranges)
    if steady_start
        find_steady_start!(rhs, x, t_end; ranges)
    end
    times = collect(range(0.0, Float64(t_end); length=n_steps + 1))
    integrator, event_log = event_integrator(system, method, rhs, x, times)
    recorded = Dict(name => zeros(n_outputs(block), length(times)) for (name, block) in zip(system.names, system.blocks))
    indexed_sources = findall(block -> block isa IndexedSignalSource, system.blocks)
    if isempty(indexed_sources)
        record_dense_outputs!(recorded, rhs, integrator, x, times)
    else
        record_dense_outputs!(recorded, rhs, integrator, x, times, indexed_sources)
    end
    # 거의 동시에 일어난 사건은 처리 순서와 기록 시각 순서가 다를 수 있다.
    sort!(event_log; by=event -> event.time_s)
    result = SimulationResult(times, recorded, copy(system.names), event_log)
    return result, integrator.statistics
end

"""
    event_integrator(system, method, rhs, x, times; clock=identity) -> (integrator, event_log)

사건을 찾는 적분기와, 적분하는 동안 채워지는 사건 기록. `x`는 `times[1]`의 상태이고, 첫 걸음은 `times[2]`를 넘지 않는다.
블록에는 적분 시각 t 대신 `clock(t)`를 준다. 입력 신호를 한 시각으로 고정할 때 쓴다.
"""
function event_integrator(system, method, rhs, x, times; clock=identity)
    entries, ranges, directions, terminal = system_event_layout(system)
    event_log = SimulationEvent[]
    check_edges = any(checks_edges, system.blocks)
    guard_steps = guard_output_steps(rhs, ranges)
    # 모든 출력을 센 가장 늦은 시각. 비선형 회로망은 앞에서 푼 답에서 풀이를 시작하므로, 사건이 없는 회로망도 걸음마다 한 번은 풀어 답을 따라가게 한다.
    # 사건의 자리를 찾는 동안에는 이미 지나온 시각만 다시 보므로 필요한 출력만 센다.
    followed_until_s = Ref(-Inf)

    function guards!(g, state, solver_time_s)
        t = clock(solver_time_s)
        steps = solver_time_s > followed_until_s[] ? rhs.all_steps : guard_steps
        run_steps!(kernel_output!, rhs, steps, state, t, nothing)
        followed_until_s[] = max(followed_until_s[], solver_time_s)
        for (i, guard_range) in ranges
            inputs!(rhs.input_sources, rhs.y, rhs.u, i)
            event_values!(view(g, guard_range), system.blocks[i], view(state, rhs.ranges[i]),
                rhs.u[i], t, rhs.internal_states[i])
        end
        return nothing
    end

    function affect!(state, solver_time_s, indices)
        t = clock(solver_time_s)
        evaluate_all_outputs!(rhs, state, t)
        # 동시 사건의 상태를 바꾸기 전에 모든 리셋 입력과 출력을 따로 보관한다.
        seen_inputs = event_inputs(rhs, ranges)
        held_inputs = Vector{Float64}[]
        for index in indices
            block_number, _ = entries[index]
            inputs!(rhs.input_sources, rhs.y, rhs.u, block_number)
            push!(held_inputs, copy(rhs.u[block_number]))
        end
        for (position, index) in enumerate(indices)
            block_number, local_index = entries[index]
            push!(event_log, SimulationEvent(t, system.names[block_number], local_index, true, copy_event_outputs(rhs)))
            apply_event!(view(state, rhs.ranges[block_number]), system.blocks[block_number],
                held_inputs[position], t, local_index, rhs.internal_states[block_number])
        end
        settle_event_modes!(rhs, ranges, state, t, seen_inputs)
        followed_until_s[] = solver_time_s
        if check_edges
            check_event_edges!(rhs, ranges, state, t, event_log)
        end
        return nothing
    end

    function observe!(state, solver_time_s, index)
        t = clock(solver_time_s)
        evaluate_all_outputs!(rhs, state, t)
        block_number, local_index = entries[index]
        push!(event_log, SimulationEvent(t, system.names[block_number], local_index, false, copy_event_outputs(rhs)))
        return nothing
    end

    start_s = clock(first(times))
    start_event_modes!(rhs, ranges, x, start_s, start_s + last(times) - first(times))
    if check_edges
        # 시작 시각에 표본을 읽는 블록이 이어져 있으면 앞 블록의 새 값을 다시 읽는다.
        check_event_edges!(rhs, ranges, x, start_s, event_log)
    end
    problem = event_ode_problem(method, rhs, x, times; clock)
    events = NuriODE.StateEvents(guards!, directions; terminal, affect!, observe!)
    return NuriODE.EventIntegrator(NuriODE.EventProblem(problem, events), method, times[2]), event_log
end
