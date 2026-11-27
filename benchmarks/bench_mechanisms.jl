# 021의 기구 모델 8개에서 닫힌 해, Simscape 기록, 종속 상태 수를 검사한다.
module MechanismBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("mechanical_fixtures.jl")
using .MechanicalFixtures: build_mechanism, mechanical_system, mechanism_analytic_outputs,
    record_columns, relative_error, dependent_count

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
const RECORD_STEPS = 100
const SIMSCAPE_LIMIT = 1e-7

# 닫힌 해는 021 analytic_check.jl의 식이다. B1 한계는 시제품 오차의 3배를 올림한 값이다.
# 각 행에서 방법은 DOPRI5, BDF, NDF 순이고, 방법별 오차 한계는 TOLERANCES 순이다.
const CASES = (
    (name="G1", stop_s=2.0, limits=((2e-6, 2e-8, 2e-10), (3e-5, 6e-7, 2e-8), (3e-5, 6e-7, 2e-8))),
    (name="L1", stop_s=1.0, limits=((4e-8, 5e-10, 5e-12), (3e-7, 8e-9, 2e-10), (4e-7, 7e-9, 2e-10))),
    (name="W1", stop_s=1.0, limits=((8e-7, 8e-9, 8e-11), (2e-5, 4e-7, 9e-9), (2e-5, 4e-7, 9e-9))),
    (name="W2", stop_s=1.0, limits=((8e-7, 8e-9, 8e-11), (2e-5, 4e-7, 9e-9), (2e-5, 4e-7, 9e-9))),
    (name="S1", stop_s=2.0, limits=((3e-6, 3e-8, 3e-10), (4e-5, 1e-6, 2e-8), (4e-5, 8e-7, 2e-8))),
    (name="S2", stop_s=2.0, limits=((3e-6, 3e-8, 3e-10), (4e-5, 1e-6, 3e-8), (5e-5, 9e-7, 3e-8))),
    (name="P1", stop_s=1.0, limits=((3e-6, 3e-8, 3e-10), (4e-5, 6e-7, 2e-8), (4e-5, 6e-7, 2e-8))),
    (name="P2", stop_s=1.0, limits=((2e-6, 2e-8, 2e-10), (1e-5, 3e-7, 5e-9), (2e-5, 3e-7, 5e-9))),
)

function check_mechanism(problem)
    block, source_value = build_mechanism(problem.name)
    # B3 시제품에서 각 기구는 저장 부품의 속도 제약을 하나 만든다.
    @test dependent_count(block, source_value) == 1
    system = mechanical_system(block, source_value)
    times_s = range(0.0, problem.stop_s; length=RECORD_STEPS + 1)
    analytic = mechanism_analytic_outputs(problem.name, times_s)
    # B2 simscape_mechanisms.m의 ode15s 기준 기록에서 속도, 위치, 센서 열을 읽는다.
    path = joinpath(@__DIR__, "data", "simscape_mechanisms_$(problem.name).csv")
    records = record_columns(path)
    @test records[1, :] ≈ times_s
    simscape = records[2:4, :]

    for (method_index, (label, method_type)) in enumerate(METHODS)
        for (tolerance_index, rtol) in enumerate(TOLERANCES)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(system, method; t_end=problem.stop_s, n_steps=RECORD_STEPS)
            outputs = result.outputs["net"]
            analytic_error = relative_error(outputs, analytic)
            simscape_error = relative_error(outputs, simscape)
            @printf("MECHANISM %s %s rtol=%.0e analytic=%.3e simscape=%.3e\n",
                problem.name, label, rtol, analytic_error, simscape_error)
            @test analytic_error <= problem.limits[method_index][tolerance_index]
            if rtol == 1e-10
                @test simscape_error <= SIMSCAPE_LIMIT
            end
        end
    end
    return nothing
end

@testset "021 기구 회로망 B1~B3" begin
    for problem in CASES
        @testset "$(problem.name)" begin
            check_mechanism(problem)
        end
    end
end

end
