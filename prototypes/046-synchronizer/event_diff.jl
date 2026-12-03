# SY3 사건 목록 비교 (DOPRI5, BDF, NDF rtol 1e-10, n_steps 300)와 DS1 DOPRI5 rtol 1e-6 오차 위치.
using Printf
include(joinpath(@__DIR__, "reference.jl"))
names_of(result) = [(round(e.time_s; digits=7), e.block, e.index) for e in result.events]
for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    result, _ = sy_columns("SY3", method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13), 300)
    println(label, " ", length(result.events))
    for e in result.events
        @printf("  %.9f %s %s\n", e.time_s, e.block, string(e.index))
    end
end
reference = sy_read_csv(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "synchronizer_reference_DS1.csv"))
result, columns = sy_columns("DS1", DormandPrince(; relative_tolerance=1e-6, absolute_tolerance=1e-9), 300)
for i in 1:5
    d = abs.(columns[:, i] .- reference[:, i + 1]) ./ maximum(abs.(reference[:, i + 1]))
    k = argmax(d)
    @printf("DS1 output %d max %.2e at t=%.2f, first >1e-4 at %s\n", i, d[k], reference[k, 1], string(something(findfirst(d .> 1e-4), 0) > 0 ? reference[findfirst(d .> 1e-4), 1] : "-"))
end
