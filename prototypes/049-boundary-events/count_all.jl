# 049 시험: 9개 모델 × 3 방법의 사건 수 (rtol 1e-10, atol 1e-13). 인자: 띠 바닥 [m] (기본 0).
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath("C:/Users/USER/Desktop/julia/benchmarks", "synchronizer_fixtures.jl"))
using .SynchronizerFixtures
NuriNetwork.CONE_BAND_FLOOR[] = length(ARGS) >= 1 ? parse(Float64, ARGS[1]) : 0.0
NuriNetwork.CONE_FIX_B[] = get(ENV, "FIX_B", "0") == "1"
NuriNetwork.DOG_FIX_B[] = get(ENV, "FIX_B", "0") == "1"
rtols = length(ARGS) >= 2 ? parse.(Float64, split(ARGS[2], ",")) : [1e-10]
for rtol in rtols
    for name in SYNCHRONIZER_FIXTURE_MODELS
        counts = Int[]
        errors = Float64[]
        for method_type in (DormandPrince, BDF, NDF)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(build_synchronizer_system(name), method; t_end=SYNCHRONIZER_END_S, n_steps=SYNCHRONIZER_STEPS)
            push!(counts, length(result.events))
            push!(errors, synchronizer_relative_error(synchronizer_outputs(result, name), synchronizer_reference(name)))
        end
        @printf("rtol %.0e %s events %s  ref err %s\n", rtol, name, join(counts, ","), join((@sprintf("%.2e", e) for e in errors), ","))
    end
end
