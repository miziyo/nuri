# 017c 검수: 선형 저항 공의 격자 위치 오차를 Simulink 고정 간격 영점 교차 결과(benchmarks/data/simulink_fixed_zc_linear_drag.csv)와 비교한다. 보고만 한다.
# 사용 (저장소 최상위): julia --project=. benchmarks/compare/fixed_step_events_simulink.jl
using NuriSystem, Printf
const c, g, e = big"0.1", big"9.81", big"0.9"
setprecision(BigFloat, 256)
starts = [big(0.0)]; x0s = [big(10.0)]; v0s = [big(0.0)]
for k in 1:14
    x0, v0 = x0s[end], v0s[end]
    pos(s) = x0 + (v0 + g/c) * (1 - exp(-c*s)) / c - g*s/c
    vel(s) = (v0 + g/c) * exp(-c*s) - g/c
    s = k == 1 ? sqrt(2*x0/g) : 2*v0/g
    for it in 1:200; d = pos(s)/vel(s); s -= d; abs(d) < big(1e-70) && break; end
    push!(starts, starts[end] + s); push!(x0s, big(0.0)); push!(v0s, -e * vel(s))
end
function exact(t)
    tb = big(t); k = findlast(s -> s <= tb, starts); s = tb - starts[k]
    Float64(x0s[k] + (v0s[k] + g/c) * (1 - exp(-c*s)) / c - g*s/c)
end
function ball()
    s = BlockSystem()
    add_block!(s, "ball", LimitedSecondOrderIntegrator(10.0, 0.0; lower_limit=0.0))
    add_block!(s, "drag", Gain(-0.1)); add_block!(s, "gravity", Constant(-9.81)); add_block!(s, "acceleration", Sum([1, 1])); add_block!(s, "restitution", Gain(-0.9))
    connect!(s, ("ball", 2), ("drag", 1)); connect!(s, ("drag", 1), ("acceleration", 1)); connect!(s, ("gravity", 1), ("acceleration", 2))
    connect!(s, ("acceleration", 1), ("ball", 1)); connect!(s, ("ball", 2), ("restitution", 1)); connect!(s, ("restitution", 1), ("ball", 2)); s
end
for (name, m) in (("euler", Euler()), ("heun", Heun()), ("rk4", RK4()))
    for h in (0.08, 0.04, 0.02, 0.01, 0.005, 2.5e-3, 1.25e-3, 1e-3, 5e-4, 2e-4, 1e-4)
        n = round(Int, 15 / h)
        r, _ = simulate(ball(), m; t_end=15.0, n_steps=n), nothing
        x = signal(r, "ball", 1)
        keep = r.t .<= 13.5
        err = maximum(abs.(x[keep] .- exact.(r.t[keep])))
        @printf("%s h=%-7g err=%.3e\n", name, h, err)
    end
end
println("Simulink R2026a (benchmarks/data/simulink_fixed_zc_linear_drag.csv):")
for line in readlines(joinpath(@__DIR__, "..", "data", "simulink_fixed_zc_linear_drag.csv"))
    println("  ", line)
end
