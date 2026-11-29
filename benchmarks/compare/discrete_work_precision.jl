# E1, E2의 기준해 대비 정확도와 NuriSystem 실행 시간을 잰다.
# 사용: julia --project=. benchmarks/compare/discrete_work_precision.jl <결과.csv>

using Printf
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate, simulate_events

include(joinpath(@__DIR__, "..", "discrete_fixtures.jl"))
using .DiscreteFixtures

const RECORD_STEPS = 100
const METHODS = (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))

function solve_discrete_once(fixture, method)
    return simulate(fixture.build(), method; t_end=fixture.stop_s, n_steps=RECORD_STEPS)
end

# 솔레노이드 측정과 같이 0.1 s 이상인 묶음을 7회 재고 뒤 5회 평균을 쓴다.
function timed_discrete_solve(fixture, method)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            solve_discrete_once(fixture, method)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = (elapsed_ns / repeats) * 1e-9
    end
    return sum(view(samples_s, 3:7)) / 5
end

function measure_discrete_point(name, solver, fixture, method, rtol, reference)
    try
        result, statistics = simulate_events(fixture.build(), method;
            t_end=fixture.stop_s, n_steps=RECORD_STEPS)
        outputs = discrete_output_matrix(result, fixture)
        scd = -log10(discrete_relative_error(outputs, reference))
        elapsed_s = timed_discrete_solve(fixture, method)
        return scd, statistics.steps, statistics.failed_steps, statistics.rhs_evaluations, elapsed_s
    catch exception
        if exception isa InterruptException
            rethrow()
        end
        @printf(stderr, "%s %s %.1e: %s\n", name, solver, rtol, sprint(showerror, exception))
        return NaN, 0, 0, 0, NaN
    end
end

function discrete_work_precision(output_path)
    open(output_path, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for name in ("E1", "E2")
            fixture = discrete_fixture(name)
            reference = discrete_reference(name)
            for (solver, method_type) in METHODS
                for grid_index in 4:2:48
                    rtol = 10.0^(-(3 + grid_index / 4))
                    atol = 1e-3 * rtol
                    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
                    scd, nsteps, nfailed, nfevals, elapsed_s =
                        measure_discrete_point(name, solver, fixture, method, rtol, reference.outputs)
                    @printf(io, "%s,%s,%.6e,%.6e,%.4f,%d,%d,%d,%.6e\n",
                        name, solver, rtol, atol, scd, nsteps, nfailed, nfevals, elapsed_s)
                end
            end
        end
    end
    return nothing
end

if length(ARGS) != 1
    throw(ArgumentError("Usage: discrete_work_precision.jl <results.csv>"))
end
discrete_work_precision(only(ARGS))
