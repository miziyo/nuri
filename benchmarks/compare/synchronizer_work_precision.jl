# SY1~SY6, DS1~DS3의 기준해 대비 정확도와 NuriSystem 실행 시간을 잰다.
# 자동 절대 허용치는 끈 기본값이다 (auto_scale_absolute_tolerance=false). 허용 오차는 atol = 1e-3 rtol이다.
# 합성 부품 `sync`로 조립한 모델을 잰다 (펼친 회로망은 손 조립과 같다).
# 사용: julia --project=. benchmarks/compare/synchronizer_work_precision.jl <결과.csv>

using Printf
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate

include(joinpath(@__DIR__, "..", "synchronizer_fixtures.jl"))
using .SynchronizerFixtures

const METHODS = (("dopri5", DormandPrince, 48), ("bdf", BDF, 46), ("ndf", NDF, 46))

function solve_synchronizer(name, method)
    system = build_synchronizer_system(name)
    return simulate(system, method; t_end=SYNCHRONIZER_END_S, n_steps=SYNCHRONIZER_STEPS)
end

# 한 묶음을 0.1 s 이상 재고 7회 중 뒤 5회의 평균을 구한다.
function timed_synchronizer_solve(name, method)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            solve_synchronizer(name, method)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = (elapsed_ns / repeats) * 1e-9
    end
    return sum(view(samples_s, 3:7)) / 5
end

function measure_synchronizer_point(name, solver, method, rtol, reference)
    try
        result = solve_synchronizer(name, method)
        scd = -log10(synchronizer_relative_error(synchronizer_outputs(result, name), reference))
        elapsed_s = timed_synchronizer_solve(name, method)
        return scd, elapsed_s
    catch exception
        if exception isa InterruptException
            rethrow()
        end
        @printf(stderr, "%s %s %.1e: %s\n", name, solver, rtol, sprint(showerror, exception))
        return NaN, NaN
    end
end

function synchronizer_work_precision(output_path)
    open(output_path, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for name in SYNCHRONIZER_FIXTURE_MODELS
            reference = synchronizer_reference(name)
            for (solver, method_type, last_grid_index) in METHODS
                for grid_index in 4:2:last_grid_index
                    rtol = 10.0^(-(3 + grid_index / 4))
                    atol = 1e-3 * rtol
                    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
                    scd, elapsed_s = measure_synchronizer_point(name, solver, method, rtol, reference)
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
    throw(ArgumentError("Usage: synchronizer_work_precision.jl <results.csv>"))
end
synchronizer_work_precision(only(ARGS))
