# 시제품 017c: NuriSystem 블록 시스템에서 고정 간격 풀이기(Euler, Heun, RK4)의 상태 이벤트를 되돌림(rollback)으로 처리한다.
# fixed_step_events.jl의 규칙을 실제 블록(NetworkBlock, limited_second_order_integrator)에 붙였다.
#
# 규칙:
#   1. 격자 t_n → t_{n+1}을 한 걸음 Φ(x, t, h)로 계산한다 (Φ = 같은 방법의 한 걸음).
#   2. 감시 함수가 정해진 방향으로 0을 지났으면 φ_k(τ) = g_k(Φ(x, t, τ), t + τ)의 근을 Illinois 법으로 찾는다.
#   3. 종료 사건(상태를 바꾸는 사건)이 있으면 가장 이른 τ*에서 x ← Φ(x, t, τ*)로 가고, 같은 시각(4 eps)의 사건을 모두 적용한다.
#      그 뒤 남은 길이를 한 걸음으로 계산한다. 한 격자 걸음 안에서 되풀이한다.
#   4. 관찰 사건(상태를 바꾸지 않는 사건)은 τ에서 기록만 하고 걸음을 나누지 않는다.
#   5. 사건 시각이 격자 시각과 같으면 (4 eps) 그 격자의 기록을 먼저 하고 사건을 적용한다 (017a: 사건 전 기록은 사건 전 모드).
#   6. 재시작 직후의 왼쪽 감시 값은 015와 같이 δ = min(max(100 eps, 1e-9 h), h)에서 Φ(x, t, δ)로 읽는다. 0이면 δ를 10배씩 늘린다.
module FixedStepSystemProto

using NuriSystem
using NuriSystem: prepare_simulation, system_event_layout, start_event_modes!, refresh_event_modes!,
    evaluate_all_outputs!, inputs!, event_values!, apply_event!, advance, copy_event_outputs,
    SimulationResult, SimulationEvent, n_outputs
using NuriODE: crosses_event

export simulate_fixed_events_proto

function simulate_fixed_events_proto(system, method; t_end, n_steps)
    rhs, x = prepare_simulation(system)
    entries, ranges, directions, terminal = system_event_layout(system)
    times = collect(range(0.0, Float64(t_end); length=n_steps + 1))
    guard_count = length(directions)
    event_log = SimulationEvent[]
    counters = (steps=Ref(0), rollbacks=Ref(0), guard_calls=Ref(0))

    function guards!(g, state, t)
        counters.guard_calls[] += 1
        evaluate_all_outputs!(rhs, state, t)
        for (i, guard_range) in ranges
            inputs!(rhs.input_sources, rhs.y, rhs.u, i)
            event_values!(view(g, guard_range), system.blocks[i], view(state, rhs.ranges[i]),
                rhs.u[i], t, rhs.internal_states[i])
        end
        return nothing
    end

    function affect!(state, t, indices)
        evaluate_all_outputs!(rhs, state, t)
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
        evaluate_all_outputs!(rhs, state, t)
        block_number, local_index = entries[index]
        push!(event_log, SimulationEvent(t, system.names[block_number], local_index, false, copy_event_outputs(rhs)))
        return nothing
    end

    step(state, t, h) = (counters.steps[] += 1; advance(method, rhs, state, t, h))

    # φ_k(τ)의 근. 왼쪽 끝은 탐침 시각 left_tau.
    function locate(state, t, k, left_tau, left_value, right_tau, right_value, g_probe)
        updated_side = 0
        for iteration in 1:200
            if right_tau - left_tau <= 4 * eps(t + right_tau)
                break
            end
            tau = right_tau - right_value * (right_tau - left_tau) / (right_value - left_value)
            if !isfinite(tau) || tau <= left_tau || tau >= right_tau
                tau = (left_tau + right_tau) / 2
            end
            guards!(g_probe, step(state, t, tau), t + tau)
            value = g_probe[k]
            if (value > 0) == (left_value > 0)
                left_tau = tau
                left_value = value
                if updated_side == 1
                    right_value /= 2
                end
                updated_side = 1
            else
                right_tau = tau
                right_value = value
                if updated_side == -1
                    left_value /= 2
                end
                updated_side = -1
            end
        end
        return right_tau
    end

    g_left = zeros(guard_count)
    g_right = zeros(guard_count)
    g_probe = zeros(guard_count)
    left_tau = zeros(guard_count)
    root_tau = fill(Inf, guard_count)
    fresh = true
    pending = Int[]
    pending_time = NaN

    start_event_modes!(rhs, ranges, x, first(times), last(times))
    recorded = Dict(name => zeros(n_outputs(block), length(times)) for (name, block) in zip(system.names, system.blocks))
    for n in eachindex(times)
        evaluate_all_outputs!(rhs, x, times[n])
        for i in eachindex(system.blocks)
            recorded[system.names[i]][:, n] = rhs.y[i]
        end
        if !isempty(pending)
            affect!(x, pending_time, pending)
            empty!(pending)
            fresh = true
        end
        if n > n_steps
            break
        end
        t = times[n]
        t_grid = times[n + 1]
        events_here = 0
        while true
            h = t_grid - t
            x_trial = step(x, t, h)
            guards!(g_right, x_trial, t_grid)
            if fresh
                delta = min(max(100 * eps(t_grid), 1e-9 * h), h)
                guards!(g_probe, step(x, t, delta), t + delta)
                for k in 1:guard_count
                    guard_delta = delta
                    value = g_probe[k]
                    while value == 0 && 10 * guard_delta < h
                        guard_delta *= 10
                        g_extra = zeros(guard_count)
                        guards!(g_extra, step(x, t, guard_delta), t + guard_delta)
                        value = g_extra[k]
                    end
                    g_left[k] = value
                    left_tau[k] = guard_delta
                end
            end
            fill!(root_tau, Inf)
            first_terminal = Inf
            for k in 1:guard_count
                if crosses_event(g_left[k], g_right[k], directions[k])
                    root_tau[k] = locate(x, t, k, left_tau[k], g_left[k], h, g_right[k], g_probe)
                    if terminal[k]
                        first_terminal = min(first_terminal, root_tau[k])
                    end
                end
            end
            limit = isfinite(first_terminal) ? first_terminal + 4 * eps(t_grid) : Inf
            observed = sort([k for k in 1:guard_count if !terminal[k] && isfinite(root_tau[k]) && root_tau[k] <= limit]; by=k -> root_tau[k])
            for k in observed
                observe!(step(x, t, root_tau[k]), t + root_tau[k], k)
            end
            if !isfinite(first_terminal)
                x = x_trial
                copyto!(g_left, g_right)
                fill!(left_tau, 0.0)
                fresh = false
                break
            end
            counters.rollbacks[] += 1
            events_here += 1
            if events_here > 10_000
                error("too many events in one step at t = $t")
            end
            indices = [k for k in 1:guard_count if terminal[k] && root_tau[k] <= limit]
            if h - first_terminal <= 4 * eps(t_grid)
                # 격자 시각의 사건: 기록 뒤에 적용한다.
                x = x_trial
                pending = indices
                pending_time = t_grid
                break
            end
            x = step(x, t, first_terminal)
            t = t + first_terminal
            affect!(x, t, indices)
            fresh = true
        end
    end
    sort!(event_log; by=event -> event.time_s)
    return SimulationResult(times, recorded, copy(system.names), event_log),
        (steps=counters.steps[], rollbacks=counters.rollbacks[], guard_calls=counters.guard_calls[])
end

end
