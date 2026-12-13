# 사용 방법은 julia --project=. benchmarks/compare/electrical_variable_work_precision.jl <결과.csv>다.

using Printf
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate

include(joinpath(@__DIR__, "..", "electrical_variable_fixtures.jl"))
using .ElectricalVariableFixtures

const RECORD_STEPS = 100
const METHODS = (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))

function solve_once(index, method)
    circuit = electrical_variable_circuit(index)
    system = build_electrical_variable_system(circuit)
    return simulate(system, method; t_end=circuit.stop_s, n_steps=RECORD_STEPS)
end

# 055a와 같이 0.1 s 이상인 묶음을 7회 재고 처음 2회를 뺀 평균을 쓴다.
function timed_solve(index, method)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            solve_once(index, method)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = (elapsed_ns / repeats) * 1e-9
    end
    return sum(view(samples_s, 3:7)) / 5
end

function measure_point(index, solver, rtol, method, reference)
    try
        result = solve_once(index, method)
        relative_error = electrical_variable_relative_error(result.outputs["net"], reference)
        return -log10(relative_error), timed_solve(index, method)
    catch error
        if error isa InterruptException
            rethrow()
        end
        @warn "Electrical variable work-precision point failed" problem="C$index" solver rtol exception=error
        return NaN, NaN
    end
end

# 기준해 CSV의 상대 오차에서 유효 숫자 수 −log₁₀(error)를 계산해 기록한다.
function electrical_variable_work_precision(output_path)
    open(output_path, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for index in (1, 2, 3, 5)
            reference = electrical_variable_reference(index).outputs
            for (solver, method_type) in METHODS
                for grid_index in 4:2:48
                    rtol = 10.0^(-(3 + grid_index / 4))
                    atol = 1e-3 * rtol
                    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
                    # BDF·NDF는 rtol < 1e-14 (격자 46, 48)를 풀지 않고 NaN으로 기록한다.
                    # 055a에서 이 두 점은 최소 걸음 오류로 끝났고, 055b C3 BDF 1e-15는
                    # 1,000만 걸음 뒤에도 t = 2.9e-6 s였다 (끝나지 않음). 풀이기에 걸음 수 상한이 없다.
                    # 이 점들은 반올림 한계 밖이라 판정을 바꾸지 못한다 (기억 spec-precheck 10, 029).
                    skip_point = solver != "dopri5" && grid_index > 44
                    if skip_point
                        scd, elapsed_s = NaN, NaN
                    else
                        scd, elapsed_s = measure_point(index, solver, rtol, method, reference)
                    end
                    # 공개 simulate 경로에서 수집하지 않는 통계는 0으로 쓴다.
                    @printf(io, "C%d,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", index, solver, rtol, atol, scd, elapsed_s)
                    @printf("C%d %s %.1e scd %.2f %.4f s\n", index, solver, rtol, scd, elapsed_s)
                end
            end
        end
    end
    return nothing
end

if length(ARGS) != 1
    throw(ArgumentError("Usage: electrical_variable_work_precision.jl <results.csv>"))
end
electrical_variable_work_precision(only(ARGS))
