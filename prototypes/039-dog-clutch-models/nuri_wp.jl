# 039 시제품의 속도 시험 (판정 함수 시험용 Nuri CSV). 사용: julia --project=. prototypes/039-dog-clutch-models/nuri_wp.jl <결과.csv>
# 환경 변수 NURI_NAMES로 모델을 고른다 (기본 BK1,BK2,BK3). 자동 절대 허용치는 끈다.
ENV["BL_BB"] = get(ENV, "BL_BB", "")
include(joinpath(@__DIR__, "bl_models.jl"))
read_csv(path) = reduce(hcat, [parse.(Float64, split(line, ","))[2:end] for line in readlines(path)[2:end]])
const DATA = get(ENV, "BK_REFERENCE_FOLDER", joinpath(@__DIR__, "..", "..", "benchmarks", "data"))
const NAMES = Tuple(split(get(ENV, "NURI_NAMES", "BK1,BK2,BK3"), ","))
const REFERENCES = Dict(name => read_csv(joinpath(DATA, "backlash_dog_clutch_reference_$name.csv")) for name in NAMES)
# 출력 [ω_H, ω_R, T, X]마다 (최대 절대 차이 / 기준 최대 크기)의 최대.
function bk_relative_error(result, reference)
    y = result.outputs["net"]
    values = vcat(y[1:1, :], y[3:3, :], y[5:5, :], y[6:6, :])
    worst = 0.0
    for k in 1:4
        scale = maximum(abs, reference[k, :])
        if scale == 0
            scale = 1.0
        end
        worst = max(worst, maximum(abs.(values[k, :] .- reference[k, :])) / scale)
    end
    return worst
end
run_model(name, method) = simulate(build_bk_system(name), method; t_end=BK_END[name], n_steps=100)
function timed_run(name, method)
    samples = zeros(7)
    for i in 1:7
        start = time_ns()
        n = 0
        elapsed = zero(start)
        while elapsed < 100_000_000
            run_model(name, method)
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
            result = run_model(name, method)
            scd = -log10(bk_relative_error(result, REFERENCES[name]))
            time_s = timed_run(name, method)
        catch error
            println(stderr, name, " ", label, " ", rtol, ": ", sprint(showerror, error)[1:min(end, 120)])
        end
        @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", name, label, rtol, 1e-3 * rtol, scd, time_s)
        flush(io)
    end
end
