# 027b 시제품의 속도 시험 (판정 함수 시험용 Nuri CSV). 사용: julia --project=. prototypes/027b-discrete/nuri_wp.jl <결과.csv>
include(joinpath(@__DIR__, "discrete_prototype.jl"))
include(joinpath(@__DIR__, "edges.jl"))
include(joinpath(@__DIR__, "simulate_hooks.jl"))
include(joinpath(@__DIR__, "reference_e2.jl"))
refs = Dict("E1" => Float64.(reference_e1()), "E2" => Float64.(reference_e2()))
builders = Dict("E1" => build_e1, "E2" => build_e2); outs = Dict("E1" => e1_outputs, "E2" => e2_outputs)
function timed(name, method)
    samples = zeros(7)
    for i in 1:7
        start = time_ns(); n = 0; el = zero(start)
        while el < 100_000_000
            simulate_hooks(builders[name](), method; t_end=2.0, n_steps=100); n += 1; el = time_ns() - start
        end
        samples[i] = el / n * 1e-9
    end
    return sum(samples[3:7]) / 5
end
open(ARGS[1], "w") do io
    println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
    for name in ("E1", "E2"), (label, mt) in (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF)), m in 4:2:48
        rtol = 10.0^(-(3 + m / 4)); method = mt(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
        scd = NaN; t = NaN
        try
            r = simulate_hooks(builders[name](), method; t_end=2.0, n_steps=100)
            scd = -log10(relative_error(outs[name](r), refs[name])); t = timed(name, method)
        catch e
            println(stderr, name, " ", label, " ", rtol, ": ", sprint(showerror, e)[1:min(end, 120)])
        end
        @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", name, label, rtol, 1e-3 * rtol, scd, t)
        flush(io)
    end
end
