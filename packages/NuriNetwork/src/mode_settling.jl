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

function settle_network_modes!(work, block, x, u, t, probe=nothing)
    p = NetworkPoint(work.z, x, u, t)
    saved_guards = probe === nothing ? nothing : similar(work.guard_values)
    saved_z = probe === nothing ? nothing : similar(work.z)
    try
        for round in 1:(2 * length(block.components) + 2)
            solve_network!(work, block, x, u, t)
            visit_groups!(guards!, (work.guard_values,), block.groups, p, work.modes)
            changed = settle_one_mode!(work, block, p, probe, saved_guards, saved_z)
            if !changed
                return nothing
            end
        end
        throw(ArgumentError("network modes did not settle at t = $t"))
    finally
        fill!(work.frozen, false)
    end
end

function settle_one_mode!(work, block, p, probe, saved_guards, saved_z)
    probe_point = nothing
    # 전환 가능 여부는 묶음 순서 대신 부품 추가 순서로 검사한다.
    for i in eachindex(block.components)
        view = block.views[i]
        if work.frozen[i] || isempty(view.guards)
            continue
        end
        component = block.components[i]
        mode = work.modes[i]
        for (local_guard, guard) in enumerate(view.guards)
            guard_value = work.guard_values[guard]
            use_probe = guard_value == 0 && probe !== nothing
            if use_probe && probe_point === nothing
                probe_point = solve_mode_probe!(saved_guards, saved_z, work, block, p, probe)
            end
            point = use_probe ? probe_point : p
            if block.directions[guard] == 0
                candidate = settled_mode(component, view, point, mode)
            else
                value = use_probe ? saved_guards[guard] : guard_value
                candidate = value > 0 ? next_mode(component, mode, local_guard, view, point) : mode
            end
            if candidate != mode
                work.modes[i] = candidate
                return true
            end
        end
    end
    return false
end
