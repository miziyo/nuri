# 시제품 017c: 우변이 매끄러운 튀는 공(선형 공기 저항 v̇ = −g − c v)으로 RK4의 고정 간격 사건 차수를 잰다.
# C21의 이차 저항 −β v|v|는 꼭대기(v = 0)에서 2계 도함수가 끊겨 RK4 차수가 4보다 낮다 (fixed_step_system_orders.jl).
# 닫힌 해 (비행 시작 x0, v0):
#   v(t) = (v0 + g/c) e^{−c t} − g/c
#   x(t) = x0 + (v0 + g/c)(1 − e^{−c t})/c − g t / c
# 튐 시각은 x(t) = 0의 근을 BigFloat Newton 법으로 찾는다. 튐 뒤 v ← −e v.
# 사용 (저장소 최상위): julia --project=. prototypes/017-electrical-diode/fixed_step_linear_drag.jl
include(joinpath(@__DIR__, "fixed_step_system.jl"))
using .FixedStepSystemProto
using NuriSystem
using Printf

const GRAVITY = 9.81
const DRAG = 0.1
const RESTITUTION = 0.9
const BOUNCES = 10

function linear_drag_bounces(count)
    setprecision(BigFloat, 256)
    g = BigFloat("9.81")
    c = BigFloat("0.1")
    e = BigFloat("0.9")
    x0 = big(10.0)
    v0 = big(0.0)
    start = big(0.0)
    times = BigFloat[]
    for k in 1:count
        position(t) = x0 + (v0 + g / c) * (1 - exp(-c * t)) / c - g * t / c
        speed(t) = (v0 + g / c) * exp(-c * t) - g / c
        # 꼭대기 뒤에서 시작해 내려가는 쪽의 근을 찾는다.
        t = v0 > 0 ? big(4) * v0 / g : sqrt(2 * x0 / g)
        if x0 == 0
            t = 2 * v0 / g
        end
        for iteration in 1:200
            step = position(t) / speed(t)
            t -= step
            if abs(step) < big(1e-60)
                break
            end
        end
        start += t
        push!(times, start)
        v0 = -e * speed(t)
        x0 = big(0.0)
    end
    return times
end

function linear_drag_system()
    system = BlockSystem()
    add_block!(system, "ball", LimitedSecondOrderIntegrator(10.0, 0.0; lower_limit=0.0))
    add_block!(system, "drag", Gain(-DRAG))
    add_block!(system, "gravity", Constant(-GRAVITY))
    add_block!(system, "acceleration", Sum([1, 1]))
    add_block!(system, "restitution", Gain(-RESTITUTION))
    connect!(system, ("ball", 2), ("drag", 1))
    connect!(system, ("drag", 1), ("acceleration", 1))
    connect!(system, ("gravity", 1), ("acceleration", 2))
    connect!(system, ("acceleration", 1), ("ball", 1))
    connect!(system, ("ball", 2), ("restitution", 1))
    connect!(system, ("restitution", 1), ("ball", 2))
    return system
end

reference = Float64.(linear_drag_bounces(BOUNCES))
println("기준 튐 시각: ", join([@sprintf("%.6f", t) for t in reference], " "))
steps = Dict("euler" => [4e-4, 2e-4, 1e-4, 5e-5], "heun" => [8e-3, 4e-3, 2e-3, 1e-3], "rk4" => [8e-2, 4e-2, 2e-2, 1e-2, 5e-3])
for (name, method) in (("euler", Euler()), ("heun", Heun()), ("rk4", RK4()))
    errors = Float64[]
    for h in steps[name]
        t_end = ceil(reference[end]) + 1
        result, stats = simulate_fixed_events_proto(linear_drag_system(), method; t_end, n_steps=round(Int, t_end / h))
        push!(errors, maximum(abs.(event_times(result, "ball")[1:BOUNCES] .- reference)))
    end
    orders = [log(errors[k] / errors[k + 1]) / log(2) for k in 1:length(errors) - 1]
    @printf("  %-6s %s | 차수 %s\n", name, join([@sprintf("h=%.3g: %.3e", h, e) for (h, e) in zip(steps[name], errors)], "  "),
        join([@sprintf("%.2f", p) for p in orders], " "))
end
