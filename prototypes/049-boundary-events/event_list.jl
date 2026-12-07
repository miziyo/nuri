# 049 조사: Synchronizer 시험 모델의 사건 목록을 방법별로 출력한다 (rtol 1e-10, atol 1e-13).
# 실행: julia --project=<저장소> event_list.jl SY3 [NDF,BDF,DOPRI5]
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(@__DIR__, "..", "..", "benchmarks", "synchronizer_fixtures.jl"))
using .SynchronizerFixtures

name = ARGS[1]
methods = length(ARGS) >= 2 ? split(ARGS[2], ",") : ["DOPRI5", "BDF", "NDF"]
types = Dict("DOPRI5" => DormandPrince, "BDF" => BDF, "NDF" => NDF)
for solver in methods
    method = types[solver](; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    result = simulate(build_synchronizer_system(name), method; t_end=SYNCHRONIZER_END_S, n_steps=SYNCHRONIZER_STEPS)
    println("== $name $solver events=", length(result.events))
    for event in result.events
        @printf("  t=%.12f %s index=%d\n", event.time_s, event.block, event.index)
    end
end
