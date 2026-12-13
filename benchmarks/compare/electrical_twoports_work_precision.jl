# A1, A3, A4, A5의 해석해 대비 정확도와 NuriSystem 실행 시간을 잰다.
# 사용 방법은 julia --project=. benchmarks/compare/electrical_twoports_work_precision.jl <결과.csv>다.

using Printf
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate

include(joinpath(@__DIR__, "..", "electrical_twoports_fixtures.jl"))
using .ElectricalTwoportsFixtures

const RECORD_STEPS = 100
const METHODS = (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))

function solve_once(name, method)
    circuit = electrical_twoports_circuit(name)
    system = build_electrical_twoports_system(circuit.network)
    return simulate(system, method; t_end=circuit.stop_s, n_steps=RECORD_STEPS)
end

# 자기 모델과 같이 0.1 s 이상인 묶음을 7회 재고 처음 2회를 뺀 평균을 쓴다.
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

function measure_point(name, solver, rtol, method, reference)
    try
        result = solve_once(name, method)
        relative_error = electrical_twoports_relative_error(result.outputs["net"], reference)
        return -log10(relative_error), timed_solve(name, method)
    catch error
        if error isa InterruptException
            rethrow()
        end
        @warn "Electrical two-ports work-precision point failed" name solver rtol exception=error
        return NaN, NaN
    end
end

function electrical_twoports_work_precision(output_path)
    open(output_path, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for name in ("A1", "A3", "A4", "A5")
            reference = electrical_twoports_reference(name).outputs
            for (solver, method_type) in METHODS
                for grid_index in 4:2:48
                    rtol = 10.0^(-(3 + grid_index / 4))
                    atol = 1e-3 * rtol
                    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
                    scd, elapsed_s = measure_point(name, solver, rtol, method, reference)
                    # 공개 simulate 경로에서 수집하지 않는 통계는 0으로 쓴다.
                    @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", name, solver, rtol, atol, scd, elapsed_s)
                    @printf("%s %s %.1e scd %.2f %.4f s\n", name, solver, rtol, scd, elapsed_s)
                end
            end
        end
    end
    return nothing
end

if length(ARGS) != 1
    throw(ArgumentError("Usage: electrical_twoports_work_precision.jl <results.csv>"))
end
electrical_twoports_work_precision(only(ARGS))
