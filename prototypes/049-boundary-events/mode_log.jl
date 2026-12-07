# 049 조사: 모드 전환 기록 (MODE_LOG). 실행: julia --project=<wt049> mode_log.jl SY3 NDF 2.0 2.6 [부품번호]
const MODE_LOG = Any[]
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath("C:/Users/USER/Desktop/julia/benchmarks", "synchronizer_fixtures.jl"))
using .SynchronizerFixtures
name, solver = ARGS[1], ARGS[2]
t_start, t_stop = parse(Float64, ARGS[3]), parse(Float64, ARGS[4])
component_filter = length(ARGS) >= 5 ? parse(Int, ARGS[5]) : 0
types = Dict("DOPRI5" => DormandPrince, "BDF" => BDF, "NDF" => NDF)
method = types[solver](; relative_tolerance=1e-10, absolute_tolerance=1e-13)
result = simulate(build_synchronizer_system(name), method; t_end=3.0, n_steps=300)
println("events ", length(result.events))
last = nothing
for entry in MODE_LOG
    t, component, guard, old, new, kind = entry
    if t_start <= t <= t_stop && (component_filter == 0 || component == component_filter)
        if old != new || kind == :event
            @printf("t=%.9f comp=%d guard=%d %d -> %d %s\n", t, component, guard, old, new, string(kind))
        end
    end
end
