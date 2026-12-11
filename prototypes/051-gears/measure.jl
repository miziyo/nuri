# 051 시제품 측정: 모델 16개 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol)의 기준해 상대 오차,
# rtol 1e-10의 Simscape 상대 차이, 사건 수. 실행: julia --project=<저장소> measure.jl <기준해 폴더> <Simscape 폴더> [모델...]
include("nuri_proto.jl")
include("cmp.jl")
ref_folder = ARGS[1]
sim_folder = ARGS[2]
names = length(ARGS) >= 3 ? ARGS[3:end] : MODEL_NAMES
methods = [("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF)]
for name in names
    ref = load(joinpath(ref_folder, "gears_reference_$name.csv"))
    sim = load(joinpath(sim_folder, "simscape_gears_$name.csv"))
    for (label, M) in methods
        errs = Float64[]
        simdiff = NaN
        events = -1
        elapsed = NaN
        for rtol in (1e-6, 1e-8, 1e-10)
            cols, result = try
                nuri_columns(name, M(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol))
            catch err
                println(name, " ", label, " rtol ", rtol, " ERROR ", first(sprint(showerror, err), 120))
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
