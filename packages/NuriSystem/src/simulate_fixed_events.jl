# 고정 간격 걸음에서 감시 함수의 근을 찾아 원래 기록 격자로 돌아간다.

using NuriCore: ConvergenceError

struct FixedStepEventStatistics
    step_calls::Int
    terminal_events::Int
    observed_events::Int
    guard_evaluations::Int
end

mutable struct FixedStepEventWork{Method, RHS}
    method::Method
    rhs::RHS
    entries::Vector{Tuple{Int, Int}}
    ranges::Vector{Tuple{Int, UnitRange{Int}}}
    directions::Vector{Int}
    terminal::Vector{Bool}
    g_left::Vector{Float64}
    g_right::Vector{Float64}
    g_probe::Vector{Float64}
    left_offsets_s::Vector{Float64}
    root_offsets_s::Vector{Float64}
    indices::Vector{Int}
    observed::Vector{Int}
    event_log::Vector{SimulationEvent}
    check_edges::Bool
    fresh::Bool
    step_calls::Int
    terminal_events::Int
    observed_events::Int
    guard_evaluations::Int
end

function fixed_event_step!(work, x, t, dt)
    work.step_calls += 1
    return advance(work.method, work.rhs, x, t, dt)
end

function fixed_event_guards!(work, values, x, t)
    rhs = work.rhs
    # 출력 기록에만 쓰이는 블록도 감시 함수의 입력을 만들 수 있다.
    evaluate_all_outputs!(rhs, x, t)
    for (i, guard_range) in work.ranges
        inputs!(rhs.input_sources, rhs.y, rhs.u, i)
        event_values!(view(values, guard_range), rhs.system.blocks[i], view(x, rhs.ranges[i]),
            rhs.u[i], t, rhs.internal_states[i])
    end
    work.guard_evaluations += 1
    return nothing
end

function probe_fixed_guards!(work, values, x, t, offset_s)
    state = fixed_event_step!(work, x, t, offset_s)
    fixed_event_guards!(work, values, state, t + offset_s)
    return nothing
end

function set_fixed_event_left!(work, x, t, grid_s, dt)
    # 감시 함수가 0에서 출발해 같은 걸음 안에서 다시 교차할 수 있다.
    delta_s = min(max(100 * eps(grid_s), 1e-9 * dt), dt)
    fixed_event_guards!(work, work.g_probe, x, t)
    start_values = copy(work.g_probe)
    probe_fixed_guards!(work, work.g_left, x, t, delta_s)
    for i in eachindex(work.g_left)
        if NuriODE.is_before_crossing(start_values[i]) &&
                NuriODE.crosses_event(start_values[i], work.g_left[i], work.directions[i])
            # 0에서 교차 방향으로 출발했다 (`NuriODE.before_crossing`).
            work.g_left[i] = start_values[i]
            work.left_offsets_s[i] = 0.0
            continue
        end
        offset_s = delta_s
        value = work.g_left[i]
        # 값이 아직 0인 감시 함수만 더 오른쪽에서 읽는다.
        while value == 0 && 10 * offset_s < dt
            offset_s *= 10
            probe_fixed_guards!(work, work.g_probe, x, t, offset_s)
            value = work.g_probe[i]
        end
        work.g_left[i] = value
        work.left_offsets_s[i] = offset_s
    end
    return nothing
end

function locate_fixed_event!(work, x, t, dt, index)
    left_s = work.left_offsets_s[index]
    right_s = dt
    left_value = work.g_left[index]
    right_value = work.g_right[index]
    tolerance_s = 4 * eps(t + dt)
    # Illinois 법의 가중치가 `before_crossing`의 값을 0으로 만들 수 있으므로 왼쪽의 부호를 따로 둔다.
    left_positive = left_value > 0
    ends_at_zero = right_value == 0
    updated_side = 0
    for iteration in 1:200
        if right_s - left_s <= tolerance_s
            break
        end
        # 할선이 구간을 줄이지 못하면 이분점을 같은 방법의 짧은 걸음으로 평가한다.
        offset_s = right_s - right_value * (right_s - left_s) / (right_value - left_value)
        if !isfinite(offset_s) || offset_s <= left_s || offset_s >= right_s
            offset_s = (left_s + right_s) / 2
        end
        probe_fixed_guards!(work, work.g_probe, x, t, offset_s)
        value = work.g_probe[index]
        # 같은 끝점이 연속으로 남으면 Illinois 법의 가중치를 적용한다.
        if NuriODE.stays_before(value, left_positive, ends_at_zero)
            left_s = offset_s
            left_value = value
            if updated_side == 1
                right_value /= 2
            end
            updated_side = 1
        else
            right_s = offset_s
            right_value = value
            if updated_side == -1
                left_value /= 2
            end
            updated_side = -1
        end
    end
    # 넘어간 쪽의 상태에서 모드를 갱신할 수 있도록 오른쪽 끝을 택한다.
    return right_s
end

function find_fixed_event_roots!(work, x, t, dt)
    first_terminal_s = Inf
    fill!(work.root_offsets_s, Inf)
    for i in eachindex(work.directions)
        if NuriODE.crosses_event(work.g_left[i], work.g_right[i], work.directions[i])
            root_s = locate_fixed_event!(work, x, t, dt, i)
            work.root_offsets_s[i] = root_s
            if work.terminal[i]
                first_terminal_s = min(first_terminal_s, root_s)
            end
        end
    end
    return first_terminal_s
end

function record_fixed_observations!(work, x, t, limit_s)
    empty!(work.observed)
    for i in eachindex(work.root_offsets_s)
        offset_s = work.root_offsets_s[i]
        if !work.terminal[i] && isfinite(offset_s) && offset_s <= limit_s
            push!(work.observed, i)
        end
    end
    sort!(work.observed; by=i -> work.root_offsets_s[i])
    rhs = work.rhs
    for index in work.observed
        offset_s = work.root_offsets_s[index]
        state = fixed_event_step!(work, x, t, offset_s)
        time_s = t + offset_s
        evaluate_all_outputs!(rhs, state, time_s)
        block_number, local_index = work.entries[index]
        push!(work.event_log, SimulationEvent(time_s, rhs.system.names[block_number],
            local_index, false, copy_event_outputs(rhs)))
        work.observed_events += 1
    end
    return nothing
end

function apply_fixed_terminal_events!(work, x, t, max_events)
    if work.terminal_events >= max_events
        throw(ConvergenceError("too many events: more than $(max_events) terminal events"))
    end
    rhs = work.rhs
    evaluate_all_outputs!(rhs, x, t)
    seen_inputs = event_inputs(rhs, work.ranges)
    # 동시 사건의 리셋 입력은 상태나 모드를 바꾸기 전에 모두 보관한다.
    held_inputs = Vector{Float64}[]
    for index in work.indices
        block_number, local_index = work.entries[index]
        inputs!(rhs.input_sources, rhs.y, rhs.u, block_number)
        push!(held_inputs, copy(rhs.u[block_number]))
        push!(work.event_log, SimulationEvent(t, rhs.system.names[block_number],
            local_index, true, copy_event_outputs(rhs)))
    end
    for (position, index) in enumerate(work.indices)
        block_number, local_index = work.entries[index]
        apply_event!(view(x, rhs.ranges[block_number]), rhs.system.blocks[block_number],
            held_inputs[position], t, local_index, rhs.internal_states[block_number])
    end
    settle_event_modes!(rhs, work.ranges, x, t, seen_inputs)
    if work.check_edges
        check_event_edges!(rhs, work.ranges, x, t, work.event_log)
    end
    empty!(work.indices)
    work.terminal_events += 1
    work.fresh = true
    return nothing
end

function advance_fixed_event_grid!(work, x, t, grid_s, max_events)
    while true
        dt = grid_s - t
        trial_state = fixed_event_step!(work, x, t, dt)
        fixed_event_guards!(work, work.g_right, trial_state, grid_s)
        if work.fresh
            set_fixed_event_left!(work, x, t, grid_s, dt)
        end
        terminal_s = find_fixed_event_roots!(work, x, t, dt)
        limit_s = isfinite(terminal_s) ? terminal_s + 4 * eps(t + terminal_s) : Inf
        record_fixed_observations!(work, x, t, limit_s)
        if !isfinite(terminal_s)
            # 관찰 사건을 기록해도 시험 걸음은 그대로 받아들인다.
            copyto!(work.g_left, work.g_right)
            fill!(work.left_offsets_s, 0.0)
            work.fresh = false
            return trial_state
        end
        for i in eachindex(work.root_offsets_s)
            if work.terminal[i] && work.root_offsets_s[i] <= limit_s
                push!(work.indices, i)
            end
        end
        if dt - terminal_s <= 4 * eps(grid_s)
            # 격자의 사건은 다음 반복에서 출력을 기록한 뒤에 적용한다.
            return trial_state
        end
        # 시험 걸음을 버리고 사건 전 모드로 근까지 다시 전진한다.
        x = fixed_event_step!(work, x, t, terminal_s)
        t += terminal_s
        apply_fixed_terminal_events!(work, x, t, max_events)
    end
end

"""
    simulate_fixed_events(system, method; t_end, n_steps, max_events=100_000)

고정 격자 tₙ = n t_end / n_steps [s]에서 dx/dt = F(x,t)를 적분한다.
감시 함수 gᵢ(Φ(x,t,τ),t+τ) = 0의 근까지 같은 방법의 짧은 걸음을 쓴다.
종료 사건에서 상태와 모드를 바꾼 뒤 격자로 돌아가며 관찰 사건은 기록만 한다.
격자 출력은 같은 시각의 종료 사건을 적용하기 전에 기록하며,
표본 원천과 반복 수열은 격자 시각에 시작한 구간의 값을 기록한다.
결과와 걸음 호출 수, 종료 사건 시각 수, 관찰 사건 수, 감시 함수 호출 수를 반환한다.
"""
function simulate_fixed_events(system, method::Union{Euler, Heun, RK4}; t_end, n_steps, max_events=100_000)
    if any(block -> block isa CoSimulationBlock, system.blocks)
        throw(ArgumentError("state events cannot be combined with co-simulation blocks"))
    end
    rhs, x = prepare_simulation(system)
    entries, ranges, directions, terminal = system_event_layout(system)
    initialize_from_inputs!(rhs, x, 0.0, ranges)
    times = collect(range(0.0, Float64(t_end); length=n_steps + 1))
    guard_count = length(directions)
    work = FixedStepEventWork(method, rhs, entries, ranges, directions, terminal,
        zeros(guard_count), zeros(guard_count), zeros(guard_count),
        zeros(guard_count), fill(Inf, guard_count), Int[], Int[], SimulationEvent[],
        any(checks_edges, system.blocks), true, 0, 0, 0, 0)
    start_event_modes!(rhs, ranges, x, first(times), last(times))
    if work.check_edges
        check_event_edges!(rhs, ranges, x, first(times), work.event_log)
    end
    recorded = Dict(name => zeros(n_outputs(block), length(times)) for (name, block) in zip(system.names, system.blocks))
    indexed_sources = findall(block -> block isa IndexedSignalSource, system.blocks)
    for n in eachindex(times)
        t = times[n]
        if isempty(indexed_sources)
            record_dense_sample!(recorded, rhs, x, t, n)
        else
            record_indexed_sample!(recorded, rhs, x, t, n, indexed_sources)
        end
        if !isempty(work.indices)
            apply_fixed_terminal_events!(work, x, t, max_events)
        end
        if n <= n_steps
            x = advance_fixed_event_grid!(work, x, t, times[n + 1], max_events)
        end
    end
    sort!(work.event_log; by=event -> event.time_s)
    result = SimulationResult(times, recorded, copy(system.names), work.event_log)
    statistics = FixedStepEventStatistics(work.step_calls, work.terminal_events,
        work.observed_events, work.guard_evaluations)
    return result, statistics
end
