# 046 손 조립 시험 모델의 속도 시험 (판정 함수 시험용 Nuri CSV). 사용: julia --project=<저장소> nuri_wp.jl <결과.csv>
# 환경 변수 NURI_NAMES로 모델을 고른다 (기본 9개). 자동 절대 허용치는 끈다. 기록 301개 (0.01 s 간격).
using Printf
include(joinpath(@__DIR__, "reference.jl"))
const DATA = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
const NAMES = Tuple(split(get(ENV, "NURI_NAMES", "SY1,SY2,SY3,SY4,SY5,SY6,DS1,DS2,DS3"), ","))
const REFERENCES = Dict(name => sy_read_csv(joinpath(DATA, "synchronizer_reference_$name.csv"))[:, 2:end] for name in NAMES)
function wp_relative_error(columns, reference)
    return maximum(maximum(abs.(columns[:, i] .- reference[:, i])) / maximum(abs.(reference[:, i])) for i in axes(reference, 2))
end
function timed_run(name, method)
    samples = zeros(7)
    for i in 1:7
        start = time_ns()
        n = 0
        elapsed = zero(start)
        while elapsed < 100_000_000
            sy_columns(name, method, 300)
            n += 1
            elapsed = time_ns() - start
        end
        samples[i] = elapsed / n * 1e-9
    end
    return sum(samples[3:7]) / 5
end
open(ARGS[1], "w") do io
    println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
    for name in NAMES, (label, method_type, last_m) in (("dopri5", DormandPrince, 48), ("bdf", BDF, 46), ("ndf", NDF, 46)), m in 4:2:last_m
        rtol = 10.0^(-(3 + m / 4))
        method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        scd = NaN
        time_s = NaN
        try
            result, columns = sy_columns(name, method, 300)
            scd = -log10(wp_relative_error(columns, REFERENCES[name]))
            time_s = timed_run(name, method)
        catch error
            println(stderr, name, " ", label, " ", rtol, ": ", first(sprint(showerror, error), 120))
        end
        @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", name, label, rtol, 1e-3 * rtol, scd, time_s)
        flush(io)
    end
end
