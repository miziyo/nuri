# DS2, SY2 기준해 후보: DOPRI5 rtol 1e-14 (atol 1e-17)와 지금 기준해 (rtol 1e-13)의 차이, 사건 수.
using Printf
include(joinpath(@__DIR__, "reference.jl"))
for name in ARGS
    reference = sy_read_csv(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "synchronizer_reference_$name.csv"))[:, 2:end]
    result, columns = sy_columns(name, DormandPrince(; relative_tolerance=1e-14, absolute_tolerance=1e-17), 300)
    differences = [maximum(abs.(columns[:, i] .- reference[:, i])) / maximum(abs.(reference[:, i])) for i in axes(reference, 2)]
    @printf("%s rtol 1e-14 vs 1e-13: %s events %d\n", name, join((@sprintf("%.2e", d) for d in differences), ", "), length(result.events))
end
