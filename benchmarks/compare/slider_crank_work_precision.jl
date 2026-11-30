# SC1·SC2의 기준해 대비 정확도와 NuriSystem 실행 시간을 잰다.
# 사용: julia --project=. benchmarks/compare/slider_crank_work_precision.jl <결과.csv>

using Printf
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate

include(joinpath(@__DIR__, "..", "slider_crank_fixtures.jl"))
using .SliderCrankFixtures

const METHODS = (("dopri5", DormandPrince, 48), ("bdf", BDF, 46), ("ndf", NDF, 46))

function solve_slider_crank(name, method)
    system, _ = traced_slider_crank(name)
    return simulate(system, method; t_end=SLIDER_CRANK_STOP_S, n_steps=SLIDER_CRANK_STEPS)
end

# 028과 같이 한 묶음을 0.1 s 이상 재고 7회 중 뒤 5회의 평균을 구한다.
function timed_slider_crank_solve(name, method)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            solve_slider_crank(name, method)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = (elapsed_ns / repeats) * 1e-9
    end
    return sum(view(samples_s, 3:7)) / 5
end

function measure_slider_crank_point(name, solver, method, rtol, reference)
    try
        result = solve_slider_crank(name, method)
        scd = -log10(slider_crank_relative_error(slider_crank_outputs(result), reference))
        elapsed_s = timed_slider_crank_solve(name, method)
        return scd, elapsed_s
    catch exception
        if exception isa InterruptException
            rethrow()
        end
        @printf(stderr, "%s %s %.1e: %s\n", name, solver, rtol, sprint(showerror, exception))
        return NaN, NaN
    end
end

function slider_crank_work_precision(output_path)
    open(output_path, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for name in ("SC1", "SC2")
            reference = slider_crank_reference(name)
            for (solver, method_type, last_grid_index) in METHODS
                for grid_index in 4:2:last_grid_index
                    rtol = 10.0^(-(3 + grid_index / 4))
                    atol = 1e-3 * rtol
                    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
                    scd, elapsed_s = measure_slider_crank_point(name, solver, method, rtol, reference)
                    # 사건이 없는 simulate의 통계 열은 028의 형식대로 0을 쓴다.
                    @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", name, solver, rtol, atol, scd, elapsed_s)
                    flush(io)
                end
            end
        end
    end
    return nothing
end

if length(ARGS) != 1
    throw(ArgumentError("Usage: slider_crank_work_precision.jl <results.csv>"))
end
slider_crank_work_precision(only(ARGS))
