# 051a 시제품 측정: 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol)의 기준해 상대 오차,
# rtol 1e-10의 Simscape 상대 차이, 사건 수. 실행: julia --project=<저장소> measure.jl [모델...]
include(joinpath(@__DIR__, "nuri_proto.jl"))
include(joinpath(@__DIR__, "cmp.jl"))
names = isempty(ARGS) ? MODEL_NAMES : ARGS
methods = [("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF)]
for name in names
    ref = load(joinpath(@__DIR__, "ref", "gears_load_reference_$name.csv"))
    sim = load(joinpath(@__DIR__, "simscape", "simscape_gears_load_$name.csv"))
    for (label, M) in methods
        errs = Float64[]
        simdiff = NaN
        events = -1
        for rtol in (1e-6, 1e-8, 1e-10)
            cols, result = try
                nuri_columns(name, M(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol))
            catch err
                println(name, " ", label, " rtol ", rtol, " ERROR ", first(sprint(showerror, err), 200))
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
        flush(stdout)
    end
end
