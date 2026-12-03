using Printf
include(joinpath(@__DIR__, "reference.jl"))
for name in ("SY4", "SY6")
    lists = Dict{String, Vector{Tuple{Float64, String, Int}}}()
    for (label, method_type) in (("D", DormandPrince), ("B", BDF), ("N", NDF))
        result, _ = sy_columns(name, method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13), 300)
        lists[label] = [(round(e.time_s; digits=6), string(e.block), Int(e.index)) for e in result.events]
    end
    for label in ("B", "N")
        extra = setdiff(lists[label], lists["D"])
        missing_events = setdiff(lists["D"], lists[label])
        println(name, " ", label, " extra ", extra, " missing ", missing_events)
    end
end
reference = sy_read_csv(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "synchronizer_reference_DS1.csv"))
result, columns = sy_columns("DS1", DormandPrince(; relative_tolerance=1e-6, absolute_tolerance=1e-9), 300)
for t in (1.50, 1.52, 1.6, 2.0, 2.5, 2.78, 2.8, 3.0)
    k = round(Int, t * 100) + 1
    @printf("DS1 t=%.2f X1 ref %.6e nuri %.6e | X2 ref %.9e nuri %.9e\n", t, reference[k, 5], columns[k, 4], reference[k, 6], columns[k, 5])
end
