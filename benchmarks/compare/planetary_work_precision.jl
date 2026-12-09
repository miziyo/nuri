# 작업 050의 정확도와 풀이 시간을 잰다. 사용: julia --project=. benchmarks/compare/planetary_work_precision.jl <결과.csv>
# 자동 절대 허용치는 기본값(꺼짐)이고 atol = 1e-3 rtol이다.

using Printf
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate

include(joinpath(@__DIR__, "..", "planetary_fixtures.jl"))
using .PlanetaryFixtures

const METHODS = (("dopri5", DormandPrince, 48), ("bdf", BDF, 46), ("ndf", NDF, 46))

# 시스템 조립을 빼고 최소 0.1 s씩 7회 재어 뒤 5회의 평균을 낸다.
function timed_planetary_solve(system, method)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            simulate(system, method; t_end=PLANETARY_END_S, n_steps=PLANETARY_STEPS)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = elapsed_ns / repeats * 1e-9
    end
    return sum(view(samples_s, 3:7)) / 5
end

function measure_planetary_point(name, solver, method, rtol, reference)
    try
        records, _ = planetary_records(name, method)
        scd = -log10(planetary_relative_error(reference, records; minimum_scale=0.0))
        system = build_planetary_system(name)
        return scd, timed_planetary_solve(system, method)
    catch exception
        if exception isa InterruptException
            rethrow()
        end
        @printf(stderr, "%s %s %.1e: %s\n", name, solver, rtol, sprint(showerror, exception))
        return NaN, NaN
    end
end

function planetary_work_precision(output_path)
    open(output_path, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for name in PLANETARY_MODELS
            reference = planetary_reference(name)
            for (solver, method_type, last_grid_index) in METHODS
                for grid_index in 4:2:last_grid_index
                    rtol = 10.0^(-(3 + grid_index / 4))
                    atol = 1e-3 * rtol
                    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
                    scd, elapsed_s = measure_planetary_point(name, solver, method, rtol, reference)
                    # 공통 CSV의 풀이기 통계 열은 시제품과 같이 0으로 채운다.
                    @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", name, solver, rtol, atol, scd, elapsed_s)
                    flush(io)
                end
            end
        end
    end
    return nothing
end

if length(ARGS) != 1
    throw(ArgumentError("Usage: planetary_work_precision.jl <results.csv>"))
end
planetary_work_precision(only(ARGS))
