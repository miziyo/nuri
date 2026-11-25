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

function refresh_event_modes!(rhs, ranges, state, t)
    evaluate_outputs!(rhs, rhs.groups, state, t)
    for (i, _) in ranges
        inputs!(rhs.input_sources, rhs.y, rhs.u, i)
        refresh_mode!(rhs.internal_states[i], rhs.system.blocks[i], view(state, rhs.ranges[i]), rhs.u[i], t)
    end
    return nothing
end

function event_ode_problem(method::Union{BDF, NDF}, rhs, x, times)
    pattern = system_jacobian_pattern(rhs.system, rhs.groups, rhs.ranges, rhs.input_sources)
    return NuriODE.ODEProblem(rhs, x, (first(times), last(times)); jacobian_pattern=pattern)
end

function event_ode_problem(method::DormandPrince, rhs, x, times)
    return NuriODE.ODEProblem(rhs, x, (first(times), last(times)))
end

function copy_event_outputs(rhs)
    return Dict(name => copy(values) for (name, values) in zip(rhs.system.names, rhs.y))
end

function simulate_events(system, method; t_end, n_steps)
    if !isa(method, Union{DormandPrince, BDF, NDF})
        throw(ArgumentError("state events need method dopri5, bdf or ndf; fixed-step event handling is planned for task 017"))
    end
    if any(block -> block isa CoSimulationBlock, system.blocks)
        throw(ArgumentError("state events cannot be combined with co-simulation blocks"))
    end
    rhs, x = prepare_simulation(system)
    entries, ranges, directions, terminal = system_event_layout(system)
    times = collect(range(0.0, Float64(t_end); length=n_steps + 1))
    event_log = SimulationEvent[]

    function guards!(g, state, t)
        # 기록만 하는 블록도 감시 함수와 사건 출력에 필요하다.
        evaluate_outputs!(rhs, rhs.groups, state, t)
        for (i, guard_range) in ranges
            inputs!(rhs.input_sources, rhs.y, rhs.u, i)
            event_values!(view(g, guard_range), system.blocks[i], view(state, rhs.ranges[i]),
                rhs.u[i], t, rhs.internal_states[i])
        end
        return nothing
    end

    function affect!(state, t, indices)
        evaluate_outputs!(rhs, rhs.groups, state, t)
        # 동시 사건의 상태를 바꾸기 전에 모든 리셋 입력과 출력을 따로 보관한다.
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
        refresh_event_modes!(rhs, ranges, state, t)
        return nothing
    end

    function observe!(state, t, index)
        evaluate_outputs!(rhs, rhs.groups, state, t)
        block_number, local_index = entries[index]
        push!(event_log, SimulationEvent(t, system.names[block_number], local_index, false, copy_event_outputs(rhs)))
        return nothing
    end

    refresh_event_modes!(rhs, ranges, x, first(times))
    problem = event_ode_problem(method, rhs, x, times)
    events = NuriODE.StateEvents(guards!, directions; terminal, affect!, observe!)
    integrator = NuriODE.EventIntegrator(NuriODE.EventProblem(problem, events), method, times[2])
    recorded = Dict(name => zeros(n_outputs(block), length(times)) for (name, block) in zip(system.names, system.blocks))
    for n in eachindex(times)
        x = NuriODE.advance_events_to!(integrator, times[n])
        evaluate_outputs!(rhs, rhs.groups, x, times[n])
        for i in eachindex(system.blocks)
            recorded[system.names[i]][:, n] = rhs.y[i]
        end
    end
    # 거의 동시에 일어난 사건은 처리 순서와 기록 시각 순서가 다를 수 있다.
    sort!(event_log; by=event -> event.time_s)
    result = SimulationResult(times, recorded, copy(system.names), event_log)
    return result, integrator.statistics
end
