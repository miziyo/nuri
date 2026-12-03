using Printf
include(joinpath(@__DIR__, "reference.jl"))
for name in ARGS
reference = sy_read_csv(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "synchronizer_reference_$name.csv"))
for (label, method_type) in (("BDF", BDF), ("NDF", NDF), ("DOPRI5", DormandPrince))
    for rtol in (1e-10, 1e-11, 1e-12)
        result, columns = sy_columns(name, method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol), 300)
        parts = String[]
        for i in 1:size(columns, 2)
            d = abs.(columns[:, i] .- reference[:, i + 1]) ./ maximum(abs.(reference[:, i + 1]))
            k = argmax(d)
            push!(parts, @sprintf("%.1e@%.2f", d[k], reference[k, 1]))
        end
        @printf("%s %s %.0e: %s events %d\n", name, label, rtol, join(parts, " "), length(result.events))
    end
end
end
