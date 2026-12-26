# 걸음 보간으로 감시 함수의 방향 교차를 찾는다.

"""
    before_crossing(value, direction)

방향이 있는 감시 함수의 값이 정확히 0이면, 아직 교차하지 않은 쪽의 가장 작은 수로 바꾼다.
교차는 부호가 바뀔 때만 잡는다. 값이 0에 머물다가 교차 방향으로 커지는 감시 함수 (예: 행정 끝에서 쉬던 물체)는
0을 그대로 두면 사건을 놓친다. 0에서 반대 방향으로 가면 사건이 아니므로 결과는 같다.
"""
@inline function before_crossing(value, direction)
    return value == 0 && direction != 0 ? -direction * nextfloat(0.0) : value
end

is_before_crossing(value) = abs(value) == nextfloat(0.0)

function evaluate_guards!(integrator, values, x, t)
    integrator.problem.events.guards!(values, x, t)
    integrator.guard_evaluations += 1
    return nothing
end

function probe_guards!(integrator, values, t)
    interpolate_event!(integrator.buffer, integrator.solver, t)
    evaluate_guards!(integrator, values, integrator.buffer, t)
    return nothing
end

function set_event_left!(integrator, left_s, right_s)
    if !integrator.first_step
        fill!(integrator.left_times, left_s)
        return nothing
    end

    # 재시작에서 g = 0을 그대로 쓰면 첫 걸음 안의 짧은 왕복을 놓친다.
    # 반올림보다 큰 δ로 출발 방향을 읽되 걸음 길이 h를 넘지 않는다.
    # 단, 사건 뒤 재시작 (처음 시작이 아님)에서 방향이 있는 감시 함수가 재시작 점과 δ 사이에서
    # 그 방향으로 교차하면 재시작 점의 값을 왼쪽 표본으로 써서 교차를 잡는다 (되맞춤이 다른 부품의
    # 미끄럼을 반올림 크기로 만든 경우). 처음 시작과 방향 0 감시 함수에는 쓰지 않는다: 방금 사건을 낸
    # 감시 함수의 반올림 잔차 (≈ 1e-15)가 가짜 사건이 된다. `before_crossing`이 0을 바꾼 값은 처음 시작에도 쓴다.
    step_s = right_s - left_s
    delta_s = min(max(100 * eps(right_s), 1e-9 * step_s), step_s)
    probe_s = min(left_s + delta_s, right_s)
    # BDF 보간은 왼쪽 끝에서 반올림만큼 어긋난다. 정확히 0인 값을 알아보게 출발 상태를 그대로 쓴다.
    evaluate_guards!(integrator, integrator.g_probe, integrator.state, left_s)
    restart_values = copy(integrator.g_probe)
    probe_guards!(integrator, integrator.g_left, probe_s)
    for i in eachindex(integrator.g_left)
        restart_value = restart_values[i]
        direction = integrator.problem.events.directions[i]
        if (integrator.restarts > 0 || is_before_crossing(restart_value)) && direction != 0 &&
                crosses_event(restart_value, integrator.g_left[i], direction)
            integrator.g_left[i] = restart_value
            integrator.left_times[i] = left_s
            continue
        end
        guard_delta_s = delta_s
        guard_time_s = probe_s
        guard_value = integrator.g_left[i]
        # 아직 0인 감시 함수의 왼쪽 표본만 더 오른쪽으로 옮긴다.
        while guard_value == 0 && 10 * guard_delta_s < step_s
            guard_delta_s *= 10
            guard_time_s = left_s + guard_delta_s
            probe_guards!(integrator, integrator.g_probe, guard_time_s)
            guard_value = integrator.g_probe[i]
        end
        integrator.g_left[i] = guard_value
        integrator.left_times[i] = guard_time_s
    end
    return nothing
end

function crosses_event(left_value, right_value, direction)
    falling = direction <= 0 && left_value > 0 && right_value <= 0
    rising = direction >= 0 && left_value < 0 && right_value >= 0
    return falling || rising
end

# 걸음 안에서 본 `value`가 아직 교차하지 않은 쪽인가. 올라가는 감시 함수의 정확한 0은 교차하지 않은 쪽이다 (끄는 전압과 같으면 아직 켜져 있다).
# 다만 걸음 끝에서도 0이면 (`ends_at_zero`, 접촉이 끝난 뒤의 힘처럼 0에 머문다) 0은 교차를 지난 쪽이다. 처음 0이 된 때를 찾아야 한다.
@inline stays_before(value, left_positive::Bool, ends_at_zero::Bool) =
    left_positive ? value > 0 : value < 0 || (value == 0 && !ends_at_zero)

function locate_event!(integrator, index, left_s, right_s)
    probe_guards!(integrator, integrator.g_probe, left_s)
    left_value = integrator.g_probe[index]
    probe_guards!(integrator, integrator.g_probe, right_s)
    right_value = integrator.g_probe[index]
    if is_before_crossing(integrator.g_left[index])
        # 보간의 반올림이 0에서 출발한 값의 부호를 바꾸지 않게 걸음 왼쪽 끝의 값을 쓴다.
        left_value = integrator.g_left[index]
    end
    # Illinois 법의 가중치와 보간의 반올림이 왼쪽 값을 0으로 만들 수 있으므로 왼쪽의 부호를 따로 둔다.
    left_positive = integrator.g_left[index] > 0
    ends_at_zero = right_value == 0
    updated_side = 0
    tried_beside_end = false
    for iteration in 1:200
        margin_s = 2 * eps(right_s)
        if right_s - left_s <= 2 * margin_s
            break
        end
        # 할선으로 근을 추정한다. 유한하지 않으면 이분점을 쓴다.
        t = right_s - right_value * (right_s - left_s) / (right_value - left_value)
        beside_end = t < left_s + margin_s || t > right_s - margin_s
        if !isfinite(t) || (beside_end && tried_beside_end)
            t = (left_s + right_s) / 2
            beside_end = false
        elseif beside_end
            # 한쪽 끝이 이미 근이다 (시각에 비례하는 감시 함수는 할선 한 번에 닿는다). 그 끝의 바로 옆을 보면
            # 반대쪽 끝도 붙는다. 붙지 않으면 다음에는 이분점을 써서 끝을 따라 조금씩 기지 않게 한다.
            t = clamp(t, left_s + margin_s, right_s - margin_s)
        end
        tried_beside_end = beside_end
        probe_guards!(integrator, integrator.g_probe, t)
        value = integrator.g_probe[index]
        # Illinois 법은 같은 끝점이 연속으로 남으면 그 함수값만 절반으로 줄인다.
        if stays_before(value, left_positive, ends_at_zero)
            left_s = t
            left_value = value
            if updated_side == 1
                right_value /= 2
            end
            updated_side = 1
        else
            right_s = t
            right_value = value
            if updated_side == -1
                left_value /= 2
            end
            updated_side = -1
        end
    end
    # 오른쪽 끝을 택하면 교차를 지난 쪽의 상태에서 모드를 갱신할 수 있다.
    return right_s
end
