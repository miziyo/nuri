# 포트의 상대 속도를 목표에 맞추도록 충격량을 관성 상태에 나눈다.

function check_impulse_response(block, response)
    threshold = 1e-12 * maximum(abs, response; init=0.0)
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
    free_mode = reset_free_mode(component, old_mode, channel)
    reset_state = copy(x)
    if snapped_position !== nothing
        # 모서리를 조금 넘긴 사건 위치를 경계에 맞춘다.
        reset_state[local_view.states[reset_channel_state(component, channel)]] = snapped_position
    end

    final_mode = new_mode
    try
        work.modes[owner] = free_mode
        free_rates = zeros(length(reset_state))
        NuriSystem.simulation_derivatives!(free_rates, block, reset_state, u, t, work, nothing)
        velocity_before = reset_channel_velocity(component, channel, local_view,
            NetworkPoint(work.z, reset_state, u, t))

        # 포트에 단위 흐름을 주었을 때의 변화 S = ẋ_probe − ẋ_free를 구한다.
        work.modes[owner] = reset_probe_mode(component, old_mode, channel)
        probe_rates = zeros(length(reset_state))
        NuriSystem.simulation_derivatives!(probe_rates, block, reset_state, u, t, work, nothing)
        response = probe_rates .- free_rates
        check_impulse_response(block, response)

        # 자유 모드에서 v(x + S) − v(x)로 충격량에 대한 상대 속도의 기울기를 구한다.
        work.modes[owner] = free_mode
        shifted_state = reset_state .+ response
        solve_network!(work, block, shifted_state, u, t)
        velocity_at_unit_impulse = reset_channel_velocity(component, channel, local_view,
            NetworkPoint(work.z, shifted_state, u, t))
        velocity_slope = velocity_at_unit_impulse - velocity_before
        if velocity_slope == 0
            throw(ArgumentError("impulse reset needs inertia at the component ports"))
        end
        impulse = (target_velocity - velocity_before) / velocity_slope
        reset_state .+= impulse .* response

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
        work.modes[owner] = old_mode
        work.cached = false
    end

    copyto!(x, reset_state)
    work.modes[owner] = final_mode
    work.frozen[owner] = true
    return nothing
end
