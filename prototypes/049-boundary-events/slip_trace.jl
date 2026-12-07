# 049 조사: 시험 모델의 ω_H − ω_R [rad/s]를 사건 둘레에서 방법별로 촘촘히 비교한다.
# 실행: julia --project=<저장소> slip_trace.jl SY5 0.2817 0.2819
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(@__DIR__, "..", "..", "benchmarks", "synchronizer_fixtures.jl"))
using .SynchronizerFixtures
name = ARGS[1]
t_start = parse(Float64, ARGS[2])
t_stop = parse(Float64, ARGS[3])
for (solver, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    result = simulate(build_synchronizer_system(name), method; t_end=3.0, n_steps=300000)
    y = result.outputs["net"]
    first_index = round(Int, t_start / 1e-5) + 1
    last_index = round(Int, t_stop / 1e-5) + 1
    slip = y[1, first_index:last_index] .- y[3, first_index:last_index]
    k = argmin(abs.(slip))
    @printf("%s: min |ω_H − ω_R| %.3e at t=%.6f, events in window: %s\n", solver, abs(slip[k]), result.t[first_index + k - 1],
        join([@sprintf("%.6f/%d", e.time_s, e.index) for e in result.events if t_start <= e.time_s <= t_stop], ", "))
end
