# 시작과 종료 사건 뒤에 대수 해와 부품 모드를 맞춘다.

function solve_mode_probe!(saved_guards, saved_z, work, block, p, probe)
    x_probe, u_probe, t_probe = probe
    solve_network!(work, block, x_probe, u_probe, t_probe)
    copyto!(saved_z, work.z)
    probe_point = NetworkPoint(saved_z, x_probe, u_probe, t_probe)
    visit_groups!(guards!, (saved_guards,), block.groups, probe_point, work.modes)
    solve_network!(work, block, p.x, p.u, p.t)
    return probe_point
end

function settle_network_modes!(work, block, x, u, t, probe=nothing; reset=false)
    p = NetworkPoint(work.z, x, u, t)
    saved_guards = probe === nothing ? nothing : similar(work.guard_values)
    saved_z = probe === nothing ? nothing : similar(work.z)
    try
        # 한 회차에 모드 하나를 바꾼다. 감시 함수마다 모드가 바뀌는 부품 (HBridge)이 있어 감시 함수의 수도 센다.
        for round in 1:(2 * max(length(block.components), length(block.directions)) + 2)
            solve_released_network!(work, block, x, u, t)
            visit_groups!(guards!, (work.guard_values,), block.groups, p, work.modes)
            changed = settle_one_mode!(work, block, p, probe, saved_guards, saved_z, reset)
            if !changed
                work.settled_time_s = t
                return nothing
            end
        end
        throw(ArgumentError("network modes did not settle at t = $t"))
    finally
        fill!(work.frozen, false)
    end
end

# 멈춘 회로망에서는 힘이 없는 클러치도 상대 속도가 0이라 고착으로 시작한다. 그런 클러치가 많으면 구속이 겹쳐
# 식이 특이하다. 버틸 힘이 없는 고착 부품을 하나씩 놓아 다시 푼다.
function solve_released_network!(work, block, x, u, t)
    while true
        try
            return solve_network!(work, block, x, u, t)
        catch failure
            if !is_singular_failure(failure) || !release_idle_component!(work, block, x, u, t)
                rethrow()
            end
        end
    end
end

function release_idle_component!(work, block, x, u, t)
    point = NetworkPoint(work.z, x, u, t)
    for i in eachindex(block.components)
        released = idle_released_mode(block.components[i], work.modes[i], block.views[i], point)
        if released != work.modes[i]
            work.modes[i] = released
            return true
        end
    end
    return false
end

# reset이 참이면 `resets_while_settling` 부품의 양수 감시 함수에서 `velocity_reset`을 먼저 부르고,
# 요청이 있으면 현재 점 p에서 상태 x를 되맞춘다 (모드 바뀜으로 센다). reset이 거짓이면 상태를 바꿀 수 없으므로
# 요청이 있는 모드 바뀜은 건너뛴다. `resets_while_settling`이 false인 부품은 `next_mode`만 부른다.
function settle_one_mode!(work, block, p, probe, saved_guards, saved_z, reset=false)
    probe_point = nothing
    # 전환 가능 여부는 묶음 순서 대신 부품 추가 순서로 검사한다.
    for i in eachindex(block.components)
        view = block.views[i]
        component = block.components[i]
        if (work.frozen[i] && !rechecks_after_event(component)) || isempty(view.guards)
            continue
        end
        mode = work.modes[i]
        for (local_guard, guard) in enumerate(view.guards)
            guard_value = work.guard_values[guard]
            # `threshold_guard`는 켜짐의 0을 가장 작은 양수로 바꾼다. 그 값도 0으로 본다.
            use_probe = abs(guard_value) <= nextfloat(0.0) && probe !== nothing
            if use_probe && probe_point === nothing
                probe_point = solve_mode_probe!(saved_guards, saved_z, work, block, p, probe)
            end
            point = use_probe ? probe_point : p
            if block.directions[guard] == 0
                candidate = settled_mode(component, view, point, mode)
            else
                value = use_probe ? saved_guards[guard] : guard_value
                if value > 0 && resets_while_settling(component)
                    # 탐침점을 푼 뒤일 수 있으므로 현재 점 p에서 회로망을 다시 푼 해로 되맞춤 요청을 확인한다.
                    solve_network!(work, block, p.x, p.u, p.t)
                    current_point = NetworkPoint(work.z, p.x, p.u, p.t)
                    request = velocity_reset(component, mode, local_guard, view, current_point)
                    if request !== nothing
                        if reset
                            impulse_reset!(p.x, block, p.u, p.t, work, i, component, view, request)
                            return true
                        end
                        continue
                    end
                end
                candidate = value > 0 ? next_mode(component, mode, local_guard, view, point) : mode
            end
            if candidate != mode
                if reset
                    save_transition_state!(component, candidate, view, p)
                end
                work.modes[i] = candidate
                return true
            end
        end
    end
    return false
end
