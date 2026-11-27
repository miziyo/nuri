# 시제품 017c: fixed_step_system.jl의 관측 차수를 실제 블록 시스템에서 잰다.
#   (1) C21 튀는 공 (bouncing_ball.toml, 공기 저항): 처음 10번 튐 시각의 최대 오차. 기준 benchmarks/data/c21_bounces_drag.csv
#   (2) C21 이상 다이오드 RLC (NetworkBlock): 0.1 µs 표본의 i, uC 최대 오차 (최대 크기로 나눔). 기준 electrical_c21_ideal_reference.csv
# 사용 (저장소 최상위): julia --project=. prototypes/017-electrical-diode/fixed_step_system_orders.jl
include(joinpath(@__DIR__, "fixed_step_system.jl"))
using .FixedStepSystemProto
using NuriSystem
using NuriNetwork
using Printf
include(joinpath(@__DIR__, "..", "..", "benchmarks", "c21_problems.jl"))
include(joinpath(@__DIR__, "..", "..", "benchmarks", "electrical_network_fixtures.jl"))
using .ElectricalNetworkFixtures

orders(errors, steps) = [log(errors[k] / errors[k + 1]) / log(steps[k] / steps[k + 1]) for k in 1:length(errors) - 1]
function report(name, steps, errors, extra="")
    @printf("  %-14s", name)
    for (h, e) in zip(steps, errors)
        @printf("  h=%.3g: %.3e", h, e)
    end
    print("  | 차수")
    for p in orders(errors, steps)
        @printf(" %.2f", p)
    end
    println("  ", extra)
end

const METHODS = (("euler", Euler()), ("heun", Heun()), ("rk4", RK4()))
const BOUNCES = 10
bounce_reference = [parse(Float64, split(line, ",")[2]) for line in readlines(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "c21_bounces_drag.csv"))[2:BOUNCES + 1]]
ball_steps = Dict("euler" => [4e-4, 2e-4, 1e-4, 5e-5], "heun" => [8e-3, 4e-3, 2e-3, 1e-3], "rk4" => [2e-2, 1e-2, 5e-3, 2.5e-3, 1.25e-3])
println("(1) 튀는 공, 처음 $(BOUNCES)번 튐 시각의 최대 오차 [s]")
for (name, method) in METHODS
    errors = Float64[]
    for h in ball_steps[name]
        case = c21_system_case("bounce_drag")
        t_end = 20.0
        result, stats = simulate_fixed_events_proto(case.system, method; t_end, n_steps=round(Int, t_end / h))
        bounces = event_times(result, "ball")
        push!(errors, maximum(abs.(bounces[1:BOUNCES] .- bounce_reference)))
    end
    report(name, ball_steps[name], errors)
end

reference = let lines = readlines(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "electrical_c21_ideal_reference.csv"))[2:end]
    reduce(hcat, [parse.(Float64, split(line, ",")) for line in lines])
end
diode_factors = [5, 10, 20, 40]
println("(2) C21 이상 다이오드, 0.1 µs 표본의 최대 오차 (최대 크기로 나눔)")
for (name, method) in METHODS
    errors_i = Float64[]
    errors_u = Float64[]
    counts = Int[]
    elapsed = Float64[]
    for factor in diode_factors
        system = circuit_system(c21_network(ideal_diode()))
        start = time()
        result, stats = simulate_fixed_events_proto(system, method; t_end=500e-6, n_steps=5000 * factor)
        push!(elapsed, time() - start)
        current = signal(result, "circuit", 1)[1:factor:end]
        voltage = signal(result, "circuit", 2)[1:factor:end]
        push!(errors_i, maximum(abs.(current .- reference[2, :])) / maximum(abs, reference[2, :]))
        push!(errors_u, maximum(abs.(voltage .- reference[3, :])) / maximum(abs, reference[3, :]))
        push!(counts, length(result.events))
    end
    steps = 1e-7 ./ diode_factors
    report("$name i", steps, errors_i, "사건 수 $(counts)")
    report("$name uC", steps, errors_u, @sprintf("시간 %s s", join([@sprintf("%.2f", e) for e in elapsed], " ")))
end
