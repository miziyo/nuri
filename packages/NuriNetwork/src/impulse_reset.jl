# 포트의 상대 속도를 목표에 맞추도록 충격량을 관성 상태에 나눈다.

# 단위 충격량의 응답 S = ẋ_probe − ẋ_free가 관성이 아닌 상태를 바꾸지 않는지 검사한다.
# 문턱은 1e-12 max(max|S|, max|ẋ_free|)다. 다른 잠긴 부품이 포트를 묶으면 S 자체가 반올림 수준이라
# (최대 1.8e-15) 1e-12 max|S|로는 비관성 상태의 반올림 잡음 (1.7e-18)을 가려내지 못한다.
# 상태 미분 크기 max|ẋ_free|를 함께 쓰면 잡음은 통과하고, 응답이 실제로 비관성 상태를 바꾸면
# 그 크기가 응답 크기와 같은 차수라 계속 오류다.
function check_impulse_response(block, response, free_rates)
    response_scale = maximum(abs, response; init=0.0)
    rate_scale = maximum(abs, free_rates; init=0.0)
    threshold = 1e-12 * max(response_scale, rate_scale)
    for (component, local_view) in zip(block.components, block.views)
        allowed_states = momentum_states(component)
        for (local_index, state_index) in enumerate(local_view.states)
            if local_index ∉ allowed_states && abs(response[state_index]) > threshold
                throw(ArgumentError("impulse reset would change non-inertial states"))
            end
        end
    end
    return nothing
end

# 충격이 이 시간 [s] 동안 작용한다고 보고 다른 잠긴 부품이 받는 힘을 어림한다.
const IMPULSE_DURATION_S = 1e-9

# 충격의 힘을 견디지 못하는 잠긴 부품 (예: 정지 마찰)의 모드를 바꾼다. 바뀐 부품이 있으면 true다.
function release_overloaded_components!(work, block, owner, old_modes, x, u, t, free_values, probe_values, impulse)
    values = free_values .+ (impulse / IMPULSE_DURATION_S) .* (probe_values .- free_values)
    point = NetworkPoint(values, x, u, t)
    released = false
    for (i, component) in enumerate(block.components)
        if i == owner || !yields_to_impulse(component) || work.modes[i] != old_modes[i]
            continue
        end
        view = block.views[i]
        margins = fill(-1.0, isempty(view.guards) ? 0 : last(view.guards))
        guards!(margins, component, view, point, work.modes[i])
        guard = findfirst(k -> margins[view.guards[k]] > 0, eachindex(view.guards))
        if guard !== nothing
            released_mode = next_mode(component, work.modes[i], guard)
            released |= released_mode != work.modes[i]
            work.modes[i] = released_mode
        end
    end
    return released
end

# 포트에 단위 충격량을 준 상태 변화 S와 상대 속도를 목표로 바꾸는 충격량 j를 구한다. 자유 모드와 시험 모드의 대수 해도 준다.
function solve_impulse!(work, block, owner, component, local_view, old_mode, channel, target_velocity, reset_state, u, t)
    free_mode = reset_free_mode(component, old_mode, channel)
    work.modes[owner] = free_mode
    free_rates = zeros(length(reset_state))
    NuriSystem.simulation_derivatives!(free_rates, block, reset_state, u, t, work, nothing)
    velocity_before = reset_channel_velocity(component, channel, local_view,
        NetworkPoint(work.z, reset_state, u, t))
    free_values = copy(work.z)

    # 포트에 단위 흐름을 주었을 때의 변화 S = ẋ_probe − ẋ_free를 구한다.
    work.modes[owner] = reset_probe_mode(component, old_mode, channel)
    probe_rates = zeros(length(reset_state))
    NuriSystem.simulation_derivatives!(probe_rates, block, reset_state, u, t, work, nothing)
    response = probe_rates .- free_rates
    probe_values = copy(work.z)
    check_impulse_response(block, response, free_rates)

    # 자유 모드에서 v(x + S) − v(x)로 충격량에 대한 상대 속도의 기울기를 구한다.
    work.modes[owner] = free_mode
    shifted_state = reset_state .+ response
    solve_network!(work, block, shifted_state, u, t)
    velocity_at_unit_impulse = reset_channel_velocity(component, channel, local_view,
        NetworkPoint(work.z, shifted_state, u, t))
    velocity_slope = velocity_at_unit_impulse - velocity_before
    velocity_gap = target_velocity - velocity_before
    impulse = 0.0
    slope_scale = max(1.0, abs(velocity_before), abs(velocity_at_unit_impulse))
    if abs(velocity_slope) <= 1e-12 * slope_scale
        # 다른 잠긴 부품이 포트를 이미 묶으면 충격량이 상대 속도를 바꾸지 못한다 (기울기 0).
        # 상대 속도가 이미 목표이면 충격량 0으로 모드만 바꾸고, 아니면 관성이 없는 포트라 오류다.
        if abs(velocity_gap) > 1e-9 * max(1.0, abs(target_velocity), abs(velocity_before))
            throw(ArgumentError("impulse reset needs inertia at the component ports"))
        end
    else
        # 충격량 j: v_before + j (v_unit − v_before) = 목표.
        impulse = velocity_gap / velocity_slope
    end
    return response, impulse, free_values, probe_values
end

function impulse_reset!(x, block, u, t, work, owner, component, local_view, request)
    new_mode = request[1]
    target_velocity = request[2]
    snapped_position = request[3]
    # 요청의 넷째 값이 되맞춤 경로다. 세 값이면 경로 1이다.
    channel = 1
    if length(request) >= 4
        channel = request[4]
    end
    old_mode = work.modes[owner]
    old_modes = copy(work.modes)
    reset_state = copy(x)
    if snapped_position !== nothing
        # 모서리를 조금 넘긴 사건 위치를 경계에 맞춘다.
        reset_state[local_view.states[reset_channel_state(component, channel)]] = snapped_position
    end

    final_mode = new_mode
    released_modes = old_modes
    try
        response, impulse, free_values, probe_values = solve_impulse!(work, block, owner, component, local_view,
            old_mode, channel, target_velocity, reset_state, u, t)
        # 놓인 부품은 충격량을 전하지 않는다. 남은 회로로 다시 구한다.
        while any(yields_to_impulse, block.components) && impulse != 0 && release_overloaded_components!(work, block, owner,
                old_modes, reset_state, u, t, free_values, probe_values, impulse)
            response, impulse, free_values, probe_values = solve_impulse!(work, block, owner, component, local_view,
                old_mode, channel, target_velocity, reset_state, u, t)
        end
        reset_state .+= impulse .* response
        released_modes = copy(work.modes)

        # 되맞춘 상태에서 새 모드로 회로망을 다시 풀어 mode_after_reset이 그 해를 볼 수 있게 한다.
        # 그 해를 쓰지 않는 부품은 풀지 않는다: 대수 해 z는 다음 Newton 풀이의 시작값이라
        # 한 번 더 풀면 031 충돌 결과의 끝자리가 바뀐다 (문제 기록 032 1.12).
        if resolves_after_reset(component)
            work.modes[owner] = new_mode
            solve_network!(work, block, reset_state, u, t)
            reset_point = NetworkPoint(work.z, reset_state, u, t)
            final_mode = mode_after_reset(component, old_mode, new_mode, local_view, reset_point)
        end
    finally
        # 계산이 실패해도 임시 모드와 대수 해가 사건 뒤에 남지 않게 한다.
        copyto!(work.modes, released_modes)
        work.modes[owner] = old_mode
        work.cached = false
    end

    copyto!(x, reset_state)
    work.modes[owner] = final_mode
    work.frozen[owner] = true
    return nothing
end
