# 049 조사: SY3 cone 위치 X2 [m]를 방법별로 촘촘히 기록해 2.0~2.4 s를 비교한다.
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(@__DIR__, "..", "..", "benchmarks", "synchronizer_fixtures.jl"))
using .SynchronizerFixtures
name = length(ARGS) >= 1 ? ARGS[1] : "SY3"
results = Dict{String, Any}()
for (solver, method_type) in (("DOPRI5", DormandPrince), ("NDF", NDF), ("BDF", BDF))
    method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    result = simulate(build_synchronizer_system(name), method; t_end=3.0, n_steps=30000)
    results[solver] = synchronizer_outputs(result, name)
end
t = range(0, 3.0; length=30001)
for k in 20000:200:24000
    @printf("t=%.3f  X2 DOPRI5 %+.6e  NDF %+.6e  BDF %+.6e  X1 %.6e\n", t[k + 1], results["DOPRI5"][4, k + 1],
        results["NDF"][4, k + 1], results["BDF"][4, k + 1], results["DOPRI5"][3, k + 1])
end
