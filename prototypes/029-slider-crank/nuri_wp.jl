# 029 시제품의 속도 시험 (판정 함수 시험용 Nuri CSV). 사용: julia --project=. prototypes/029-slider-crank/nuri_wp.jl <결과.csv>
include(joinpath(@__DIR__, "slider_crank_prototype.jl"))
const DATA = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
const REFERENCES = Dict(name => read_csv(joinpath(DATA, "slider_crank_reference_$name.csv")) for name in ("SC1", "SC2"))
function run_model(name, method)
    system, _ = build(name)
    return simulate(system, method; t_end=2.0, n_steps=100)
end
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
    for name in ("SC1", "SC2"), (label, method_type) in (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF)), m in 4:2:48
        rtol = 10.0^(-(3 + m / 4)); method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        scd = NaN; time_s = NaN
        try
            result = run_model(name, method)
            outputs = result.outputs["net"][(end - 3):end, :]
            scd = -log10(maximum(relative_errors(outputs, REFERENCES[name]))); time_s = timed_run(name, method)
        catch error
            println(stderr, label, " ", rtol, ": ", sprint(showerror, error)[1:min(end, 120)])
        end
        @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", name, label, rtol, 1e-3 * rtol, scd, time_s)
        flush(io)
    end
end
