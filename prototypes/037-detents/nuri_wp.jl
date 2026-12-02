# 037 시제품의 속도 시험 (판정 함수 시험용 Nuri CSV). 사용: julia --project=. prototypes/037-detents/nuri_wp.jl <결과.csv>
# 환경 변수 NURI_AUTO = 1이면 자동 절대 허용치를 켠다 (기본 끔). NURI_NAMES로 모델을 고른다.
# 환경 변수 DETENT_MODES = 1이면 표 구간 모드 판을 쓴다. DETENT_REFERENCE_FOLDER로 기준해 폴더를 바꾼다.
include(joinpath(@__DIR__, "detent_prototype.jl"))
read_csv(path) = reduce(hcat, [parse.(Float64, split(line, ","))[2:end] for line in readlines(path)[2:end]])
relative_errors(outputs, reference) =
    [maximum(abs.(outputs[k, :] .- reference[k, :])) / maximum(abs, reference[k, :]) for k in axes(reference, 1)]
const DATA = get(ENV, "DETENT_REFERENCE_FOLDER", joinpath(@__DIR__, "..", "..", "benchmarks", "data"))
const NAMES = Tuple(split(get(ENV, "NURI_NAMES", "N1,N2,N3"), ","))
const AUTO = get(ENV, "NURI_AUTO", "0") == "1"
const REFERENCES = Dict(name => read_csv(joinpath(DATA, "detent_reference_$name.csv")) for name in NAMES)
run_model(name, method) = simulate(build(name), method; t_end=STOP_S[name], n_steps=100)
function timed_run(name, method)
    samples = zeros(7)
    for i in 1:7
        start = time_ns(); n = 0; elapsed = zero(start)
        while elapsed < 100_000_000
            run_model(name, method); n += 1; elapsed = time_ns() - start
        end
        samples[i] = elapsed / n * 1e-9
    end
    return sum(samples[3:7]) / 5
end
open(ARGS[1], "w") do io
    println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
    for name in NAMES, (label, method_type, last_m) in (("dopri5", DormandPrince, 48), ("bdf", BDF, 46), ("ndf", NDF, 46)), m in 4:2:last_m
        rtol = 10.0^(-(3 + m / 4)); method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol, auto_scale_absolute_tolerance=AUTO)
        scd = NaN; time_s = NaN
        try
            result = run_model(name, method)
            scd = -log10(maximum(relative_errors(model_outputs(result, name), REFERENCES[name]))); time_s = timed_run(name, method)
        catch error
            println(stderr, name, " ", label, " ", rtol, ": ", sprint(showerror, error)[1:min(end, 120)])
        end
        @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", name, label, rtol, 1e-3 * rtol, scd, time_s)
        flush(io)
    end
end
