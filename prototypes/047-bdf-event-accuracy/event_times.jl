# SY2 (또는 인자 모델)의 모든 사건 시각을 DOPRI5 rtol 1e-13과 비교한다. 실행: julia --project=. event_times.jl SY2
using Printf
include(joinpath(@__DIR__, "..", "046-synchronizer", "reference.jl"))
name = isempty(ARGS) ? "SY2" : ARGS[1]
reference, _ = sy_columns(name, DormandPrince(; relative_tolerance=1e-13, absolute_tolerance=1e-16), 300)
for (label, method) in (("BDF11", BDF(; relative_tolerance=1e-11, absolute_tolerance=1e-14)),
        ("BDF12", BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-15)))
    result, _ = sy_columns(name, method, 300)
    println(label, " events ", length(result.events), " (reference ", length(reference.events), ")")
    for (k, e) in enumerate(result.events)
        if k > length(reference.events)
            break
        end
        r = reference.events[k]
        @printf("  %2d t=%.9f %s %2d  dt=%+.1e %s\n", k, e.time_s, e.block, e.index, e.time_s - r.time_s,
            (e.block == r.block && e.index == r.index) ? "" : "DIFFERENT EVENT")
    end
end
