# 포트의 상대 속도를 목표에 맞추도록 충격량을 관성 상태에 나눈다.

function check_impulse_response(block, response)
    threshold = 1e-12 * maximum(abs, response; init=0.0)
    for (component, local_view) in zip(block.components, block.views)
        allowed_states = momentum_states(component)
        for (local_index, state_index) in enumerate(local_view.states)
            if local_index ∉ allowed_states && abs(response[state_index]) > threshold
                throw(ArgumentError("impact impulse would change non-inertial states"))
            end
        end
    end
    return nothing
end

function impulse_reset!(x, block, u, t, work, owner, component, local_view, request)
    new_mode, target_velocity, snapped_position = request
    free_mode = reset_free_mode(component)
    old_mode = work.modes[owner]
    reset_state = copy(x)
    if snapped_position !== nothing
        # 모서리를 조금 넘긴 사건 위치를 경계에 맞춘다.
        reset_state[local_view.states[1]] = snapped_position
    end

    try
        work.modes[owner] = free_mode
        free_rates = zeros(length(reset_state))
        NuriSystem.simulation_derivatives!(free_rates, block, reset_state, u, t, work, nothing)
        velocity_before = across_difference(NetworkPoint(work.z, reset_state, u, t), local_view)

        # 포트에 단위 흐름을 주었을 때의 변화 S = ẋ_probe − ẋ_free를 구한다.
        work.modes[owner] = reset_probe_mode(component)
        probe_rates = zeros(length(reset_state))
        NuriSystem.simulation_derivatives!(probe_rates, block, reset_state, u, t, work, nothing)
        response = probe_rates .- free_rates
        check_impulse_response(block, response)

        # 자유 모드에서 v(x + S) − v(x)로 충격량에 대한 상대 속도의 기울기를 구한다.
        work.modes[owner] = free_mode
        shifted_state = reset_state .+ response
        solve_network!(work, block, shifted_state, u, t)
        velocity_at_unit_impulse = across_difference(NetworkPoint(work.z, shifted_state, u, t), local_view)
        velocity_slope = velocity_at_unit_impulse - velocity_before
        if velocity_slope == 0
            throw(ArgumentError("hard stop impact needs inertia at its ports"))
        end
        impulse = (target_velocity - velocity_before) / velocity_slope
        reset_state .+= impulse .* response
    finally
        # 계산이 실패해도 임시 모드와 대수 해가 사건 뒤에 남지 않게 한다.
        work.modes[owner] = old_mode
        work.cached = false
    end

    copyto!(x, reset_state)
    work.modes[owner] = new_mode
    work.frozen[owner] = true
    return nothing
end
