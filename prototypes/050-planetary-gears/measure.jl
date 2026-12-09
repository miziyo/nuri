# 050 시제품 측정: 모델 8개 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol)의 기준해 상대 오차,
# rtol 1e-10의 Simscape 상대 차이, 사건 수, 희소·조밀 차이.
include("nuri_proto.jl")
include("cmp.jl")
const DATA = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
methods = [("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF)]
for name in MODEL_NAMES
    ref = load(joinpath(DATA, "planetary_reference_$name.csv"))
    sim = load(joinpath(DATA, "simscape_planetary_$name.csv"))
    for (label, M) in methods
        errs = Float64[]
        simdiff = NaN
        events = -1
        for rtol in (1e-6, 1e-8, 1e-10)
            cols, result = try
                nuri_columns(name, M(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol))
            catch err
                println(name, " ", label, " rtol ", rtol, " ERROR ", first(sprint(showerror, err), 60))
                push!(errs, NaN)
                continue
            end
            push!(errs, rel(ref, cols))
            if rtol == 1e-10
                simdiff = rel(sim, cols)
                events = length(result.events)
            end
        end
        @printf("%s %-6s ref %.3g %.3g %.3g  simscape %.3g  events %d\n", name, label, errs..., simdiff, events)
    end
    a, _ = nuri_columns(name, BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11); linear_solver=:sparse)
    b, _ = nuri_columns(name, BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11); linear_solver=:dense)
    @printf("%s sparse-dense %.3g\n", name, rel(a, b))
end
