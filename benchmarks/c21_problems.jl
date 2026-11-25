# ARGESIM C21의 두 모델과 기준해에 대한 정확도 지표를 정의한다.

using NuriCore: load_case
using NuriODE: ODEProblem, StateEvents, EventProblem, DormandPrince, BDF, NDF
using NuriSystem: Gain, event_times, event_signal
import NuriSystem

const C21_GRAVITY_M_S2 = 9.81
const C21_DRAG_PER_M = 0.002
const C21_RESTITUTION = 0.9
const C21_REST_SPEED_M_S = 1e-10
const C21_LINEAR_LIMIT_S = 27.129019335614225
const C21_DRAG_LIMIT_S = 25.589457570117118
const C21_COMPENSATING_SPEED_M_S = 4.405230456446481

function c21_tolerances()
    return [10.0^(-(3 + n / 4)) for n in 0:2:36]
end

function c21_bounce_problem(; drag_per_m=C21_DRAG_PER_M, x0_m=10.0, v0_m_s=0.0,
        end_s=30.0, rest_speed_m_s=C21_REST_SPEED_M_S, resting=Ref(false))
    function rhs!(dx, x, t)
        if resting[]
            fill!(dx, 0.0)
        else
            # 비행 중 위치 미분은 속도, 가속도는 중력과 이차 공기 저항의 합이다.
            dx[1] = x[2]
            dx[2] = -C21_GRAVITY_M_S2 - drag_per_m * x[2] * abs(x[2])
        end
        return nothing
    end
    function guards!(g, x, t)
        # 바닥에 정지하면 충돌 감시를 비활성화한다.
        g[1] = resting[] ? 1.0 : x[1]
        return nothing
    end
    function affect!(x, t, indices)
        # 충돌에서 높이를 0으로 맞추고 반발 계수로 위쪽 속도를 구한다.
        x[1] = 0.0
        x[2] = -C21_RESTITUTION * x[2]
        if x[2] < rest_speed_m_s
            x[2] = 0.0
            resting[] = true
        end
        return nothing
    end
    problem = ODEProblem(rhs!, [x0_m, v0_m_s], (0.0, end_s))
    return EventProblem(problem, StateEvents(guards!, [-1]; affect!))
end

function c21_flight_acceleration(v)
    return -C21_GRAVITY_M_S2 - C21_DRAG_PER_M * v * abs(v)
end

function c21_contact_acceleration(x, v)
    # 질량 1 kg에서 스프링과 댐퍼의 힘을 중력에 더한다.
    return -C21_GRAVITY_M_S2 - 1e6 * x - 500.0 * v
end

function c21_contact_problem(heights_m, depressions_m; in_contact=Ref(false))
    function rhs!(dx, x, t)
        dx[1] = x[2]
        if in_contact[]
            dx[2] = c21_contact_acceleration(x[1], x[2])
            # 접촉 중에는 눌림이 위치 변화와 반대로 움직여 x + w가 일정하다.
            dx[3] = -x[2]
        else
            dx[2] = c21_flight_acceleration(x[2])
            # 비행 중에는 눌림 w가 k/d = 2000 s⁻¹의 비율로 감소한다.
            dx[3] = -2000.0 * x[3]
        end
        return nothing
    end
    function guards!(g, x, t)
        # 비행은 x + w = 0, 접촉은 스프링과 댐퍼의 합력이 0이면 끝난다.
        g[1] = in_contact[] ? -1e6 * x[1] - 500.0 * x[2] : x[1] + x[3]
        g[2] = x[2]
        return nothing
    end
    function affect!(x, t, indices)
        in_contact[] = !in_contact[]
        return nothing
    end
    function observe!(x, t, index)
        acceleration_m_s2 = in_contact[] ? c21_contact_acceleration(x[1], x[2]) : c21_flight_acceleration(x[2])
        # v = 0에서 가속도가 음수면 높이의 극대, 그 밖의 접촉 사건은 눌림의 극대다.
        if acceleration_m_s2 < 0
            push!(heights_m, x[1])
        elseif in_contact[]
            push!(depressions_m, x[3])
        end
        return nothing
    end
    problem = ODEProblem(rhs!, [10.0, 0.0, 0.0], (0.0, 4.5))
    return EventProblem(problem, StateEvents(guards!, [-1, 0]; terminal=[true, false], affect!, observe!))
end

function c21_reference_bounces(filename)
    path = joinpath(@__DIR__, "data", filename)
    return [parse(Float64, split(line, ',')[2]) for line in Iterators.drop(eachline(path), 1)]
end

function c21_reference_data()
    linear_times_s = c21_reference_bounces("c21_bounces_linear.csv")
    drag_times_s = c21_reference_bounces("c21_bounces_drag.csv")
    heights_m = Float64[]
    depressions_m = Float64[]
    path = joinpath(@__DIR__, "data", "c21_contact_reference.csv")
    for line in Iterators.drop(eachline(path), 1)
        kind, _, value = split(line, ',')
        if kind == "apex"
            push!(heights_m, parse(Float64, value))
        elseif kind == "deepest"
            push!(depressions_m, parse(Float64, value))
        end
    end
    return (; linear_times_s, drag_times_s, heights_m, depressions_m)
end

function c21_bounce_times(solution)
    return [event.time_s for event in solution.events if event.index == 1]
end

function c21_bounce_error(bounces_s, reference_s, count=30)
    if length(bounces_s) < count
        return NaN
    end
    # 첫 count번의 시각을 맞춰 가장 큰 절대 오차 [s]를 구한다.
    return maximum(abs(bounces_s[i] - reference_s[i]) for i in 1:count)
end

function c21_contact_error(heights_m, depressions_m, reference)
    if length(heights_m) < 10 || length(depressions_m) < 10
        return NaN
    end
    # 첫 높이는 초기 조건이다. 이후 높이 아홉 개와 눌림 열 개의 상대 오차를 잰다.
    height_error = maximum(abs(heights_m[i] - reference.heights_m[i]) / abs(reference.heights_m[i]) for i in 2:10)
    depression_error = maximum(abs(depressions_m[i] - reference.depressions_m[i]) /
        abs(reference.depressions_m[i]) for i in 1:10)
    return max(height_error, depression_error)
end

function c21_system_case(problem; without_drag=false)
    filename = problem == "contact" ? "bouncing_ball_contact.toml" : "bouncing_ball.toml"
    case = load_case(joinpath(@__DIR__, "..", "examples", "system", filename))
    system = NuriSystem.system_from_case(case)
    if without_drag
        system.blocks[NuriSystem.block_index(system, "drag")] = Gain(0.0)
    end
    simulation = case.params["simulation"]
    return (; system, t_end=simulation["t_end"], n_steps=simulation["n_steps"])
end

function c21_system_extrema(result)
    heights_m = [10.0]
    depressions_m = Float64[]
    accelerations_m_s2 = event_signal(result, "apex", "acceleration")
    modes = event_signal(result, "apex", "mode")
    positions_m = event_signal(result, "apex", "x")
    compressions_m = event_signal(result, "apex", "w")
    for i in eachindex(accelerations_m_s2)
        if accelerations_m_s2[i] < 0
            push!(heights_m, positions_m[i])
        elseif modes[i] > 0.5
            push!(depressions_m, compressions_m[i])
        end
    end
    return heights_m, depressions_m
end
