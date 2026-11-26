# 시제품 017: 튀는 공의 RK4 관측 차수가 4보다 낮은 원인 확인.
# 가설: 공기 저항 −β v|v|의 2계 도함수가 꼭대기(v = 0)에서 끊겨 RK4의 국소 오차가 그 걸음에서 줄어든다.
# 확인: 꼭대기를 상태를 바꾸지 않는 사건(감시 함수 v, 양쪽 방향)으로 넣어 그 점에서 걸음을 나눈다.
include(joinpath(@__DIR__, "fixed_step_events.jl"))
using NuriODE: ODEProblem, StateEvents, EventProblem
const BOUNCES = 10
reference = [parse(Float64, split(l, ",")[2]) for l in readlines(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "c21_bounces_drag.csv"))[2:BOUNCES + 1]]
function ball(split_apex)
    function rhs!(dx, x, t)
        dx[1] = x[2]
        dx[2] = -9.81 - 0.002 * x[2] * abs(x[2])
        return nothing
    end
    function guards!(g, x, t)
        g[1] = x[1]
        if split_apex
            g[2] = x[2]
        end
        return nothing
    end
    function affect!(x, t, indices)
        if 1 in indices
            x[1] = 0.0
            x[2] = -0.9 * x[2]
        end
        return nothing
    end
    directions = split_apex ? [-1, 0] : [-1]
    return EventProblem(ODEProblem(rhs!, [10.0, 0.0], (0.0, reference[end] + 0.5)), StateEvents(guards!, directions; affect!))
end
for split_apex in [false, true]
    steps = [4e-2, 2e-2, 1e-2, 5e-3, 2.5e-3]
    errors = Float64[]
    for h in steps
        x, log, rec = solve_fixed(ball(split_apex), :rk4, h)
        bounces = [t for (t, k) in log if k == 1][1:BOUNCES]
        push!(errors, maximum(abs.(bounces .- reference)))
    end
    report("rk4 꼭대기 나눔=$split_apex", steps, errors)
end
