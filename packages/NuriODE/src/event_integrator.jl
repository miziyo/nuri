# 가변 간격 풀이기의 걸음을 검사하고 종료 사건에서 재시작한다.

event_solver(problem, method::DormandPrince, first_stop_s) =
    DormandPrinceIntegrator(problem, method, first_stop_s)
event_solver(problem, method::Union{BDF, NDF}, first_stop_s) =
    BDFIntegrator(problem, method, first_stop_s)
function event_solver(problem, method, first_stop_s)
    throw(ArgumentError("state events need method DormandPrince, BDF or NDF; fixed-step methods handle events in NuriSystem.simulate"))
end

restarted_solver(::DormandPrinceIntegrator, problem, method, first_stop_s) =
    DormandPrinceIntegrator(problem, method, first_stop_s)
restarted_solver(previous::BDFIntegrator, problem, method, first_stop_s) =
    BDFIntegrator(previous, problem, first_stop_s)

event_step!(solver::DormandPrinceIntegrator, stop_s) = advance_dopri5_step!(solver, stop_s)
event_step!(solver::BDFIntegrator, stop_s) = advance_bdf_step!(solver, stop_s)
event_state(solver::DormandPrinceIntegrator) = solver.state
event_state(solver::BDFIntegrator) = solver.work.x
interpolate_event!(y, solver::DormandPrinceIntegrator, t) = dense_output!(y, solver, t)
interpolate_event!(y, solver::BDFIntegrator, t) = bdf_interpolate!(y, solver, t)
event_statistics(solver::DormandPrinceIntegrator) = dopri5_statistics(solver)
event_statistics(solver::BDFIntegrator) = bdf_statistics(solver)

"""
    EventIntegrator(problem::EventProblem, method, first_stop_s=last(problem.problem.t_span))

초기값 문제 dx/dt = f(x,t)를 적분하며 감시 함수 gᵢ(x,t) = 0의 교차를 찾는다.
시작 또는 재시작의 첫 걸음은 δ = max(100 eps(tᵣ), 10⁻⁹(tᵣ − tₗ)) 뒤의
부호를 쓴다. Illinois 법으로 구간 폭을 4 eps(tᵣ)까지 줄여 오른쪽 끝을 택한다.
가장 이른 종료 사건과 4 eps(t*) 이내의 종료 사건을 함께 처리한다.
그 범위까지의 비종료 사건을 먼저 관찰하고 x⁺ = R(x⁻,t*)에서 재시작한다.
시각과 걸음 간격은 [s], 상태는 성분별 SI 단위를 쓴다.
"""
mutable struct EventIntegrator{Problem, Method, Solver}
    problem::Problem
    method::Method
    solver::Solver
    time_s::Float64
    state::Vector{Float64}
    step_start_s::Float64
    pending_terminal::Bool
    pending_time_s::Float64
    pending_limit_s::Float64
    first_step::Bool
    pending_restart::Bool
    g_left::Vector{Float64}
    g_right::Vector{Float64}
    g_probe::Vector{Float64}
    left_times::Vector{Float64}
    root_times::Vector{Float64}
    buffer::Vector{Float64}
    observed::Vector{Int}
    indices::Vector{Int}
    events::Vector{EventRecord}
    finished_statistics::ODEStatistics
    statistics::ODEStatistics
    restarts::Int
    guard_evaluations::Int
end

function EventIntegrator(problem::EventProblem, method, first_stop_s=last(problem.problem.t_span))
    start_s, end_s = problem.problem.t_span
    target_s = Float64(first_stop_s)
    if !isfinite(target_s) || target_s <= start_s || target_s > end_s
        throw(ArgumentError("first_stop_s must be in (t0, t_end]"))
    end
    solver = event_solver(problem.problem, method, target_s)
    state = copy(problem.problem.x0)
    count = length(problem.events.directions)
    finished = ODEStatistics(0, 0, 0, 0, 0, 0)
    return EventIntegrator(problem, method, solver, start_s, state,
        start_s, false, start_s, start_s, true, false,
        zeros(count), zeros(count), zeros(count), zeros(count), fill(Inf, count),
        similar(state), Int[], Int[], EventRecord[], finished, event_statistics(solver), 0, 0)
end

function total_event_statistics(finished, active)
    return ODEStatistics(finished.steps + active.steps,
        finished.failed_steps + active.failed_steps,
        finished.rhs_evaluations + active.rhs_evaluations,
        finished.jacobian_evaluations + active.jacobian_evaluations,
        finished.lu_factorizations + active.lu_factorizations,
        finished.linear_solves + active.linear_solves)
end

function restart_event_solver!(integrator, stop_s)
    original = integrator.problem.problem
    problem = ODEProblem(original.rhs!, integrator.state, (integrator.time_s, last(original.t_span));
        jacobian! = original.jacobian!, jacobian_pattern=original.jacobian_pattern,
        state_constraints=original.state_constraints)
    # 재설정 뒤의 우변과 기울기에서 시작 간격을 다시 구한다.
    previous_peak = integrator.solver.state_peak
    integrator.solver = restarted_solver(integrator.solver, problem, integrator.method, stop_s)
    if integrator.method.auto_scale_absolute_tolerance
        # "지금까지 본 최대"의 뜻이 사건 뒤에도 같도록 pᵢ = max(새 |xᵢ|, 옛 pᵢ)로 이어 간다.
        integrator.solver.state_peak .= max.(integrator.solver.state_peak, previous_peak)
    end
    integrator.first_step = true
    integrator.pending_restart = false
    return nothing
end

function find_event_roots!(integrator, right_s)
    events = integrator.problem.events
    first_terminal_s = Inf
    fill!(integrator.root_times, Inf)
    for i in eachindex(events.directions)
        if crosses_event(integrator.g_left[i], integrator.g_right[i], events.directions[i])
            root_s = locate_event!(integrator, i, integrator.left_times[i], right_s)
            integrator.root_times[i] = root_s
            if events.terminal[i]
                first_terminal_s = min(first_terminal_s, root_s)
            end
        end
    end
    return first_terminal_s
end

function record_observations!(integrator, limit_s)
    events = integrator.problem.events
    empty!(integrator.observed)
    for i in eachindex(events.terminal)
        root_s = integrator.root_times[i]
        if !events.terminal[i] && isfinite(root_s) && root_s <= limit_s
            push!(integrator.observed, i)
        end
    end
    sort!(integrator.observed; by=i -> integrator.root_times[i])
    for index in integrator.observed
        t = integrator.root_times[index]
        interpolate_event!(integrator.buffer, integrator.solver, t)
        push!(integrator.events, EventRecord(t, index, false, copy(integrator.buffer)))
        if !isnothing(events.observe!)
            events.observe!(copy(integrator.buffer), t, index)
        end
    end
    return nothing
end

function apply_terminal_events!(integrator, t, limit_s)
    events = integrator.problem.events
    if integrator.restarts >= events.max_events
        throw(NuriCore.ConvergenceError("too many events: more than $(events.max_events) terminal events"))
    end
    empty!(integrator.indices)
    interpolate_event!(integrator.buffer, integrator.solver, t)
    # 함께 처리하는 종료 사건의 시각은 모두 t*다. 관찰 기록은 실제 시각을 유지한다.
    position = length(integrator.events) + 1
    while position > 1 && integrator.events[position - 1].time_s > t
        position -= 1
    end
    for i in eachindex(events.terminal)
        if events.terminal[i] && integrator.root_times[i] <= limit_s
            push!(integrator.indices, i)
            insert!(integrator.events, position, EventRecord(t, i, true, copy(integrator.buffer)))
            position += 1
        end
    end
    integrator.state = copy(integrator.buffer)
    events.affect!(integrator.state, t, integrator.indices)
    integrator.time_s = t
    integrator.restarts += 1
    integrator.finished_statistics = total_event_statistics(integrator.finished_statistics,
        event_statistics(integrator.solver))
    integrator.pending_restart = true
    return nothing
end

function find_event_step!(integrator, stop_s)
    # 재설정한 상태와 모드에서 다음 걸음의 시작 간격을 고른다.
    if integrator.pending_restart
        restart_event_solver!(integrator, stop_s)
    end
    left_s = integrator.time_s
    event_step!(integrator.solver, stop_s)
    right_s = integrator.solver.time_s
    integrator.step_start_s = left_s

    # 받아들인 걸음의 양 끝에서 감시 함수의 교차를 찾는다.
    state = event_state(integrator.solver)
    evaluate_guards!(integrator, integrator.g_right, state, right_s)
    set_event_left!(integrator, left_s, right_s)

    terminal_s = find_event_roots!(integrator, right_s)
    # 같은 시각으로 볼 수 있는 비종료 사건도 상태를 바꾸기 전에 관찰한다.
    limit_s = isfinite(terminal_s) ? terminal_s + 4 * eps(terminal_s) : Inf
    record_observations!(integrator, limit_s)
    if isfinite(terminal_s)
        # 사건 전 모드로 기록할 수 있도록 보간 상태에서 멈춘다.
        before_event = similar(state)
        interpolate_event!(before_event, integrator.solver, terminal_s)
        integrator.state = before_event
        integrator.time_s = terminal_s
        integrator.pending_terminal = true
        integrator.pending_time_s = terminal_s
        integrator.pending_limit_s = limit_s
    else
        # 종료 사건이 없으면 받아들인 걸음의 끝 상태와 감시 함수 값을 이어 쓴다.
        integrator.time_s = right_s
        integrator.state = state
        copyto!(integrator.g_left, integrator.g_right)
        integrator.first_step = false
    end
    return nothing
end

function apply_pending_events!(integrator)
    # 재설정 뒤 보간 범위를 사건 시각 한 점으로 줄인다.
    apply_terminal_events!(integrator, integrator.pending_time_s, integrator.pending_limit_s)
    integrator.pending_terminal = false
    integrator.step_start_s = integrator.time_s
    return nothing
end

function advance_event_step!(integrator, stop_s)
    # 목표 시각까지 전진하는 기존 경로는 같은 호출에서 사건도 처리한다.
    find_event_step!(integrator, stop_s)
    if integrator.pending_terminal
        apply_pending_events!(integrator)
    end
    return nothing
end

function update_event_statistics!(integrator)
    finished = integrator.finished_statistics
    if integrator.pending_restart
        integrator.statistics = finished
    else
        integrator.statistics = total_event_statistics(finished, event_statistics(integrator.solver))
    end
    return nothing
end

"""
    advance_events_to!(integrator::EventIntegrator, stop_s)

dx/dt = f(x,t)를 감시 함수의 교차를 처리하며 `stop_s` [s]까지 적분한다.
그 시각의 종료 사건에는 재설정을 먼저 적용해 x⁺ = R(x⁻,t)를 반환한다.
"""
function advance_events_to!(integrator::EventIntegrator, stop_s)
    target_s = Float64(stop_s)
    if !isfinite(target_s) || target_s < integrator.time_s || target_s > last(integrator.problem.problem.t_span)
        throw(ArgumentError("stop_s must be in [current time, t_end]"))
    end
    # 한 걸음 API가 사건 전 상태에서 멈췄다면 다음 걸음 전에 재설정한다.
    if integrator.pending_terminal
        apply_pending_events!(integrator)
    end
    while integrator.time_s < target_s
        advance_event_step!(integrator, target_s)
    end
    update_event_statistics!(integrator)
    return integrator.state
end

"""
    solve_events(problem::EventProblem, method) -> EventSolution

dx/dt = f(x,t)를 풀고 gᵢ(x,t) = 0의 사건과 받아들인 상태를 저장한다.
종료 사건으로 잘린 걸음은 사건 뒤 상태 x⁺ = R(x⁻,t*)까지만 저장한다.
이벤트 탐색과 재시작은 `EventIntegrator`와 같은 규칙을 쓴다.
"""
function solve_events(problem::EventProblem, method)
    integrator = EventIntegrator(problem, method)
    stop_s = last(problem.problem.t_span)
    times = [integrator.time_s]
    states = copy(integrator.state)
    while integrator.time_s < stop_s
        advance_event_step!(integrator, stop_s)
        push!(times, integrator.time_s)
        append!(states, integrator.state)
    end
    update_event_statistics!(integrator)
    trajectory = reshape(states, length(problem.problem.x0), length(times))
    return EventSolution(times, trajectory, integrator.events, integrator.statistics,
        integrator.restarts, integrator.guard_evaluations)
end
