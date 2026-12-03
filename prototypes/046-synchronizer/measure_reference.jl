# 046 측정 (기준해 대비): 9개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol), 기록 301개.
# 출력별 max|차| / max|기준|의 최대, 사건 수. 실행: julia --project=<저장소> measure_reference.jl <기준해 폴더>
using Printf
include(joinpath(@__DIR__, "reference.jl"))
folder = ARGS[1]
for name in ["SY1", "SY2", "SY3", "SY4", "SY5", "SY6", "DS1", "DS2", "DS3"]
    reference = sy_read_csv(joinpath(folder, "synchronizer_reference_$name.csv"))[:, 2:end]
    for (label, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
        for rtol in (1e-6, 1e-8, 1e-10)
            result, columns = sy_columns(name, method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol), 300)
            worst = maximum(maximum(abs.(columns[:, i] .- reference[:, i])) / maximum(abs.(reference[:, i])) for i in axes(reference, 2))
            @printf("%s %s rtol=%.0e reference=%.3e events=%d\n", name, label, rtol, worst, length(result.events))
        end
    end
end
