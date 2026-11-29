# K1 코일의 닫힌 해 대비 정확도와 NuriSystem 실행 시간을 잰다.
# 사용: julia --project=. benchmarks/compare/magnetic_work_precision.jl <결과.csv>

using Printf
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate

include(joinpath(@__DIR__, "..", "magnetic_fixtures.jl"))
using .MagneticFixtures

const RECORD_STEPS = 100
const METHODS = (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))

function solve_once(name, method)
    system = build_magnetic_system(name)
    return simulate(system, method; t_end=magnetic_stop_s(name), n_steps=RECORD_STEPS)
end

# 열 모델과 같이 0.1 s 이상인 묶음을 7회 재고 처음 2회를 뺀 평균을 쓴다.
function timed_solve(name, method)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            solve_once(name, method)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = (elapsed_ns / repeats) * 1e-9
    end
    return sum(view(samples_s, 3:7)) / 5
end

function magnetic_work_precision(output_path)
    name = "K1"
    reference = magnetic_reference(name)
    open(output_path, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for (solver, method_type) in METHODS
            for grid_index in 4:2:48
                rtol = 10.0^(-(3 + grid_index / 4))
                atol = 1e-3 * rtol
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
                result = solve_once(name, method)
                scd = -log10(magnetic_relative_error(result.outputs["net"], reference.outputs))
                elapsed_s = timed_solve(name, method)
                # 공개 simulate 경로에서 수집하지 않는 통계는 0으로 쓴다.
                @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", name, solver, rtol, atol, scd, elapsed_s)
                @printf("%s %s %.1e scd %.2f %.4f s\n", name, solver, rtol, scd, elapsed_s)
            end
        end
    end
    return nothing
end

if length(ARGS) != 1
    throw(ArgumentError("Usage: magnetic_work_precision.jl <results.csv>"))
end
magnetic_work_precision(only(ARGS))
