# K1~K4의 기준해 대비 정확도와 NuriSystem 실행 시간을 잰다.
# 세 방법 모두 자동 절대 허용치 (auto_scale_absolute_tolerance=true)로 잰다. MATLAB 쪽 Simscape가 기본으로
# AutoScaleAbsTol을 켜기 때문이다. 시작 atol = 1e-3 rtol에 성분별 atolᵢ = max(atol, rtol pᵢ)를 쓴다.
# 사용: julia --project=. benchmarks/compare/cone_work_precision.jl <결과.csv>

using Printf
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate

include(joinpath(@__DIR__, "..", "cone_fixtures.jl"))
using .ConeFixtures

const METHODS = (("dopri5", DormandPrince, 48), ("bdf", BDF, 46), ("ndf", NDF, 46))

function solve_cone(name, method)
    system = build_cone_system(name)
    return simulate(system, method; t_end=cone_end_s(name), n_steps=CONE_STEPS)
end

# 한 묶음을 0.1 s 이상 재고 7회 중 뒤 5회의 평균을 구한다.
function timed_cone_solve(name, method)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            solve_cone(name, method)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = (elapsed_ns / repeats) * 1e-9
    end
    return sum(view(samples_s, 3:7)) / 5
end

function measure_cone_point(name, solver, method, rtol, reference)
    try
        result = solve_cone(name, method)
        scd = -log10(cone_relative_error(cone_outputs(result, name), reference))
        elapsed_s = timed_cone_solve(name, method)
        return scd, elapsed_s
    catch exception
        if exception isa InterruptException
            rethrow()
        end
        @printf(stderr, "%s %s %.1e: %s\n", name, solver, rtol, sprint(showerror, exception))
        return NaN, NaN
    end
end

function cone_work_precision(output_path)
    open(output_path, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for name in CONE_MODELS
            reference = cone_reference(name)
            for (solver, method_type, last_grid_index) in METHODS
                for grid_index in 4:2:last_grid_index
                    rtol = 10.0^(-(3 + grid_index / 4))
                    atol = 1e-3 * rtol
                    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol,
                        auto_scale_absolute_tolerance=true)
                    scd, elapsed_s = measure_cone_point(name, solver, method, rtol, reference)
                    # 공통 CSV의 풀이기 통계 열은 031과 같이 0으로 채운다.
                    @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", name, solver, rtol, atol, scd, elapsed_s)
                    flush(io)
                end
            end
        end
    end
    return nothing
end

if length(ARGS) != 1
    throw(ArgumentError("Usage: cone_work_precision.jl <results.csv>"))
end
cone_work_precision(only(ARGS))
