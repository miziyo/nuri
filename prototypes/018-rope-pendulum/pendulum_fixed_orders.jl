# 시제품 018: 줄 진자의 고정 간격(Euler, Heun, RK4, 017c 되돌림) 관측 차수. 지표는 F, S, 꼭대기 5개 시각(< 8 s)의 최대 오차.
include(joinpath(@__DIR__, "rope_pendulum_block.jl"))
using .RopePendulumProto, NuriSystem, Printf
const DATA = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
rows = [split(line, ",") for line in readlines(joinpath(DATA, "c21_pendulum_events.csv"))[2:end]]
const REFERENCE = vcat(parse(Float64, [r for r in rows if r[1] == "F"][1][2]), parse(Float64, [r for r in rows if r[1] == "S"][1][2]),
    [parse(Float64, r[2]) for r in rows if r[1] == "apex" && parse(Float64, r[2]) < 8])
for (name, method, steps) in (("euler", Euler(), [1e-4, 5e-5, 2.5e-5, 1.25e-5]), ("heun", Heun(), [2e-3, 1e-3, 5e-4, 2.5e-4]), ("rk4", RK4(), [1e-2, 5e-3, 2.5e-3, 1.25e-3]))
    errors = Float64[]
    for h in steps
        system = BlockSystem(); add_block!(system, "pendulum", RopePendulum())
        r = simulate(system, method; t_end=8.0, n_steps=round(Int, 8.0 / h))
        f = event_times(r, "pendulum"; index=1); s = event_times(r, "pendulum"; index=2); a = event_times(r, "pendulum"; index=3)
        times = vcat(f[1:min(1, end)], s[1:min(1, end)], a)
        push!(errors, length(times) == length(REFERENCE) ? maximum(abs.(times .- REFERENCE)) : NaN)
    end
    @printf("%-5s %s | 차수 %s\n", name, join([@sprintf("h=%.3g: %.3e", h, e) for (h, e) in zip(steps, errors)], "  "),
        join([@sprintf("%.2f", log2(errors[k] / errors[k + 1])) for k in 1:length(errors) - 1], " "))
end
