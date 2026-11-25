# 위치 하한에서 속도를 재설정하는 2차 적분기 블록을 정의한다.

"""
    LimitedSecondOrderIntegrator(x0, v0; lower_limit=0.0, rest_speed=0.0)

위치 x [m]와 속도 v [m/s]를 출력한다. 운동 모드에서 ẋ = v, v̇ = u₁ [m/s²]다.
g₁ = x − lower_limit [m]의 하강 교차에서 x를 하한으로, v를 사건 전 u₂ [m/s]로
맞춘다. u₂ < rest_speed [m/s]이면 v를 0으로 두고 정지 모드(ẋ = v̇ = 0)로 바꾼다.
정지 중 g₂ = u₁의 상승 교차에서 운동을 다시 시작한다.
"""
struct LimitedSecondOrderIntegrator <: Block
    x0_m::Float64
    v0_m_s::Float64
    lower_limit_m::Float64
    rest_speed_m_s::Float64

    function LimitedSecondOrderIntegrator(x0, v0; lower_limit=0.0, rest_speed=0.0)
        x0_m = Float64(x0)
        v0_m_s = Float64(v0)
        lower_limit_m = Float64(lower_limit)
        rest_speed_m_s = Float64(rest_speed)
        if !all(isfinite, (x0_m, v0_m_s, lower_limit_m, rest_speed_m_s))
            throw(ArgumentError("limited second-order integrator needs finite parameters"))
        end
        if x0_m < lower_limit_m
            throw(ArgumentError("initial position must be at or above the lower limit"))
        end
        if rest_speed_m_s < 0
            throw(ArgumentError("rest speed must be nonnegative"))
        end
        return new(x0_m, v0_m_s, lower_limit_m, rest_speed_m_s)
    end
end

mutable struct LimitedSecondOrderMode
    resting::Bool
end

n_inputs(::LimitedSecondOrderIntegrator) = 2
n_outputs(::LimitedSecondOrderIntegrator) = 2
n_states(::LimitedSecondOrderIntegrator) = 2
initial_state(block::LimitedSecondOrderIntegrator) = [block.x0_m, block.v0_m_s]
has_direct_feedthrough(::LimitedSecondOrderIntegrator) = false
n_events(::LimitedSecondOrderIntegrator) = 2
event_directions(::LimitedSecondOrderIntegrator) = [-1, 1]
event_terminal(::LimitedSecondOrderIntegrator) = [true, true]
simulation_internal_state(::LimitedSecondOrderIntegrator) = LimitedSecondOrderMode(false)

function outputs!(y, ::LimitedSecondOrderIntegrator, x, u, t)
    y[1] = x[1]
    y[2] = x[2]
    return nothing
end

function derivatives!(dx, ::LimitedSecondOrderIntegrator, x, u, t)
    # 운동 모드에서 위치 미분은 속도, 속도 미분은 가속도다.
    dx[1] = x[2]
    dx[2] = u[1]
    return nothing
end

function simulation_derivatives!(dx, block::LimitedSecondOrderIntegrator, x, u, t,
        mode::LimitedSecondOrderMode, workspace)
    if mode.resting
        fill!(dx, 0.0)
    else
        derivatives!(dx, block, x, u, t)
    end
    return nothing
end

function event_values!(g, block::LimitedSecondOrderIntegrator, x, u, t, mode)
    # 비활성 감시 함수에는 교차하지 않는 상수를 쓴다.
    if mode.resting
        g[1] = 1.0
        g[2] = u[1]
    else
        g[1] = x[1] - block.lower_limit_m
        g[2] = -1.0
    end
    return nothing
end

function apply_event!(x, block::LimitedSecondOrderIntegrator, u, t, index, mode)
    if index == 1
        # 하한에 놓고 사건 전 입력으로 속도를 재설정한다.
        x[1] = block.lower_limit_m
        x[2] = u[2]
        if u[2] < block.rest_speed_m_s
            x[2] = 0.0
            mode.resting = true
        end
    else
        mode.resting = false
    end
    return nothing
end

function derivative_dependencies(::LimitedSecondOrderIntegrator)
    return [[2], Int[]], [Int[], [1]]
end

function output_dependencies(::LimitedSecondOrderIntegrator)
    return [[1], [2]], [Int[], Int[]]
end
