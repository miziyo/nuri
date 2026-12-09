include("nuri_proto.jl")
include("cmp.jl")
for name in MODEL_NAMES
    try
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        t = @elapsed cols, result = nuri_columns(name, method)
        ref = load(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "planetary_reference_$name.csv"))
        @printf("%s rel %.3g  time %.2f s  events %d\n", name, rel(ref, cols), t, length(result.events))
    catch e
        println(name, " failed: ", first(sprint(showerror, e), 300))
    end
end
