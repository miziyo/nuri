# 050 시제품의 속도 시험 (판정 함수 시험용 Nuri CSV). 사용: julia --project=. prototypes/050-planetary-gears/nuri_wp.jl <결과.csv>
# 환경 변수 NURI_AUTO = 1이면 자동 절대 허용치를 켠다 (기본 끔). NURI_NAMES로 모델을 고른다.
include(joinpath(@__DIR__, "nuri_proto.jl"))
include(joinpath(@__DIR__, "cmp.jl"))
const DATA = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
const NAMES = split(get(ENV, "NURI_NAMES", join(MODEL_NAMES, ",")), ",")
const AUTO = get(ENV, "NURI_AUTO", "0") == "1"
const REFERENCES = Dict(name => load(joinpath(DATA, "planetary_reference_$name.csv")) for name in NAMES)
# 시간 측정 지표와 같은 정의: 열마다 최대 절대 오차 / 기준 열 최대 크기 (0이면 1).
function scd_of(ref, cols)
    worst = 0.0
    for j in 2:size(ref, 2)
        scale = maximum(abs, ref[:, j])
        scale = scale == 0 ? 1.0 : scale
        worst = max(worst, maximum(abs, ref[:, j] .- cols[:, j]) / scale)
    end
    return -log10(worst)
end
function timed_run(system, method)
    samples = zeros(7)
    for i in 1:7
        start = time_ns(); n = 0; elapsed = zero(start)
        while elapsed < 100_000_000
            simulate(system, method; t_end=4.0, n_steps=200); n += 1; elapsed = time_ns() - start
        end
        samples[i] = elapsed / n * 1e-9
    end
    return sum(samples[3:7]) / 5
end
open(ARGS[1], "w") do io
    println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
    for name in NAMES, (label, method_type, last_m) in (("dopri5", DormandPrince, 48), ("bdf", BDF, 46), ("ndf", NDF, 46)), m in 4:2:last_m
        rtol = 10.0^(-(3 + m / 4))
        method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol, auto_scale_absolute_tolerance=AUTO)
        scd = NaN; time_s = NaN
        try
            cols, _ = nuri_columns(name, method)
            scd = scd_of(REFERENCES[name], cols)
            system, _ = nuri_system(name)
            time_s = timed_run(system, method)
        catch error
            println(stderr, name, " ", label, " ", rtol, ": ", first(sprint(showerror, error), 120))
        end
        @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", name, label, rtol, 1e-3 * rtol, scd, time_s)
        flush(io)
    end
end
