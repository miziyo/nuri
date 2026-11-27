# 시제품 018: 줄 진자 블록의 정확도-시간 측정 (benchmarks/matlab/c21_pendulum.m과 같은 문제·지표·허용 오차).
# 사용: julia --project=. prototypes/018-rope-pendulum/pendulum_work_precision.jl <결과.csv>
include(joinpath(@__DIR__, "rope_pendulum_block.jl"))
using .RopePendulumProto, NuriSystem, Printf
using NuriODE: DormandPrince, BDF, NDF

const DATA = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
rows = [split(line, ",") for line in readlines(joinpath(DATA, "c21_pendulum_events.csv"))[2:end]]
const REFERENCE = vcat(parse(Float64, [r for r in rows if r[1] == "F"][1][2]), parse(Float64, [r for r in rows if r[1] == "S"][1][2]),
    [parse(Float64, r[2]) for r in rows if r[1] == "apex" && parse(Float64, r[2]) < 8])

function solve_once(method)
    system = BlockSystem()
    add_block!(system, "pendulum", RopePendulum())
    return simulate(system, method; t_end=8.0, n_steps=100)
end

function measured_times(result)
    f = event_times(result, "pendulum"; index=1)
    s = event_times(result, "pendulum"; index=2)
    apex = event_times(result, "pendulum"; index=3)
    return vcat(f[1:min(1, end)], s[1:min(1, end)], apex)
end

function timed_solve(method)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            solve_once(method)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = (elapsed_ns / repeats) * 1e-9
    end
    return sum(view(samples_s, 3:7)) / 5
end

open(ARGS[1], "w") do io
    println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
    for (solver, method_type) in (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF)), grid_index in 4:2:32
        rtol = 10.0^(-(3 + grid_index / 4))
        atol = 1e-3 * rtol
        method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
        times = measured_times(solve_once(method))
        scd = length(times) == length(REFERENCE) ? -log10(maximum(abs.(times .- REFERENCE))) : NaN
        elapsed_s = timed_solve(method)
        @printf(io, "pendulum,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", solver, rtol, atol, scd, elapsed_s)
    end
end
