# 같은 기계 모델을 풀어 기준해에 대한 정확도와 NuriSystem의 실행 시간을 잰다.
# 사용: julia --project=. benchmarks/compare/mechanical_work_precision.jl <결과.csv>

using Printf
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate

include(joinpath(@__DIR__, "..", "mechanical_fixtures.jl"))
using .MechanicalFixtures: build_model, build_mechanism, mechanical_system, record_columns, relative_error

const DATA = joinpath(@__DIR__, "..", "data")
const RECORD_STEPS = 100
const METHODS = (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))
const PROBLEMS = (
    (name="M5", build=build_model, stop_s=1.0),
    (name="R2", build=build_model, stop_s=2.0),
    (name="G1", build=build_mechanism, stop_s=2.0),
    (name="L1", build=build_mechanism, stop_s=1.0),
    (name="P1", build=build_mechanism, stop_s=1.0),
)

function solve_once(problem, method)
    block, source_value = problem.build(problem.name)
    system = mechanical_system(block, source_value)
    return simulate(system, method; t_end=problem.stop_s, n_steps=RECORD_STEPS)
end

# 한 묶음을 0.1 s 이상 실행하고, 7회 중 처음 2회를 버린다 (시간 측정 방법 3절).
function timed_solve(problem, method)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            solve_once(problem, method)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = (elapsed_ns / repeats) * 1e-9
    end
    return sum(view(samples_s, 3:7)) / 5
end

function mechanical_work_precision(output_path)
    open(output_path, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for problem in PROBLEMS
            # BigFloat 닫힌 해를 기록한 CSV에서 속도, 위치, 힘·토크 센서 열을 읽는다.
            path = joinpath(DATA, "mechanical_reference_$(problem.name).csv")
            reference = record_columns(path)[2:4, :]
            for (solver, method_type) in METHODS
                for grid_index in 4:2:40
                    rtol = 10.0^(-(3 + grid_index / 4))
                    atol = 1e-3 * rtol
                    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
                    result = solve_once(problem, method)
                    scd = -log10(relative_error(result.outputs["net"], reference))
                    elapsed_s = timed_solve(problem, method)
                    # 공개 simulate 경로에서 수집하지 않는 통계는 0으로 쓴다.
                    @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n",
                        problem.name, solver, rtol, atol, scd, elapsed_s)
                    @printf("%s %s %.1e scd %.2f %.4f s\n", problem.name, solver, rtol, scd, elapsed_s)
                end
            end
        end
    end
    return nothing
end

if length(ARGS) != 1
    throw(ArgumentError("사용법: mechanical_work_precision.jl <결과.csv>"))
end
mechanical_work_precision(only(ARGS))
