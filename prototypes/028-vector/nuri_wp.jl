# 028 시제품의 속도 시험 (판정 함수 시험용 Nuri CSV). 사용: julia --project=. prototypes/028-vector/nuri_wp.jl <결과.csv>
include(joinpath(@__DIR__, "vector_prototype.jl"))
const REFERENCE = Float64.(reference_v1())
function timed_run(method)
    samples = zeros(7)
    for i in 1:7
        start = time_ns(); n = 0; elapsed = zero(start)
        while elapsed < 100_000_000
            simulate(build_v1(), method; t_end=STOP_S, n_steps=100); n += 1; elapsed = time_ns() - start
        end
        samples[i] = elapsed / n * 1e-9
    end
    return sum(samples[3:7]) / 5
end
open(ARGS[1], "w") do io
    println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
    for (label, method_type) in (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF)), m in 4:2:48
        rtol = 10.0^(-(3 + m / 4)); method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        scd = NaN; time_s = NaN
        try
            result = simulate(build_v1(), method; t_end=STOP_S, n_steps=100)
            scd = -log10(relative_error(v1_outputs(result), REFERENCE)); time_s = timed_run(method)
        catch error
            println(stderr, label, " ", rtol, ": ", sprint(showerror, error)[1:min(end, 120)])
        end
        @printf(io, "V1,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", label, rtol, 1e-3 * rtol, scd, time_s)
        flush(io)
    end
end
