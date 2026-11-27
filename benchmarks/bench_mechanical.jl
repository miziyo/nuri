# 기계 회로망 10개의 닫힌 해 오차, Simscape 차이와 종속 상태 수를 검사한다.
module MechanicalBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("mechanical_fixtures.jl")
using .MechanicalFixtures: build_model, mechanical_system, analytic_outputs, record_columns,
    relative_error, dependent_count

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
const RECORD_STEPS = 100
const SIMSCAPE_LIMIT = 1e-7

# 020 B1의 한계다. 각 행에서 DOPRI5, BDF, NDF 순이며, 각 방법의 rtol은 TOLERANCES 순이다.
const CASES = (
    (name="M1", stop_s=1.0, outputs=2, dependents=0,
        limits=((1e-12, 1e-12, 1e-12), (3e-8, 3e-10, 3e-12), (2e-8, 2e-10, 2e-12))),
    (name="M2", stop_s=1.0, outputs=3, dependents=0,
        limits=((3e-6, 3e-8, 3e-10), (4e-5, 8e-7, 2e-8), (4e-5, 8e-7, 2e-8))),
    (name="M3", stop_s=0.2, outputs=2, dependents=0,
        limits=((4e-6, 3e-8, 3e-10), (7e-5, 2e-6, 3e-8), (7e-5, 2e-6, 3e-8))),
    (name="M4", stop_s=1.0, outputs=2, dependents=1,
        limits=((4e-6, 4e-8, 4e-10), (5e-5, 1e-6, 3e-8), (6e-5, 1e-6, 3e-8))),
    (name="M5", stop_s=1.0, outputs=3, dependents=1,
        limits=((5e-6, 5e-8, 5e-10), (7e-5, 2e-6, 3e-8), (7e-5, 2e-6, 3e-8))),
    (name="M6", stop_s=1.0, outputs=2, dependents=1,
        limits=((4e-6, 4e-8, 4e-10), (6e-5, 2e-6, 3e-8), (5e-5, 2e-6, 3e-8))),
    (name="M7", stop_s=1.0, outputs=3, dependents=0,
        limits=((3e-6, 2e-8, 2e-10), (2e-5, 5e-7, 2e-8), (2e-5, 5e-7, 2e-8))),
    (name="R1", stop_s=2.0, outputs=3, dependents=0,
        limits=((2e-5, 2e-7, 1e-9), (3e-4, 5e-6, 8e-8), (3e-4, 5e-6, 9e-8))),
    (name="R2", stop_s=2.0, outputs=3, dependents=0,
        limits=((3e-5, 2e-7, 2e-9), (2e-4, 5e-6, 1e-7), (2e-4, 5e-6, 1e-7))),
    (name="R3", stop_s=2.0, outputs=3, dependents=1,
        limits=((5e-6, 5e-8, 5e-10), (8e-5, 2e-6, 3e-8), (7e-5, 2e-6, 3e-8))),
)

function simscape_outputs(problem, times_s)
    # simscape_mechanical.m의 ode15s 기준 기록이다. 열은 시간, 속도, 위치, 센서 순이다.
    path = joinpath(@__DIR__, "data", "simscape_mechanical_$(problem.name).csv")
    records = record_columns(path)
    @test records[1, :] ≈ times_s
    return records[2:(problem.outputs + 1), :]
end

function check_model(problem)
    block, source_value = build_model(problem.name)
    @test dependent_count(block, source_value) == problem.dependents
    system = mechanical_system(block, source_value; source_name="force")

    times_s = range(0.0, problem.stop_s; length=RECORD_STEPS + 1)
    analytic = analytic_outputs(problem, times_s)
    simscape = simscape_outputs(problem, times_s)
    for (method_index, (label, method_type)) in enumerate(METHODS)
        for (tolerance_index, rtol) in enumerate(TOLERANCES)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(system, method; t_end=problem.stop_s, n_steps=RECORD_STEPS)
            outputs = result.outputs["net"]
            analytic_error = relative_error(outputs, analytic)
            simscape_error = relative_error(outputs, simscape)
            @printf("MECHANICAL %s %s rtol=%.0e analytic=%.3e simscape=%.3e\n",
                problem.name, label, rtol, analytic_error, simscape_error)
            @test analytic_error <= problem.limits[method_index][tolerance_index]
            if rtol == 1e-10
                @test simscape_error <= SIMSCAPE_LIMIT
            end
        end
    end
    return nothing
end

@testset "020 기계 회로망 B1~B3" begin
    for problem in CASES
        @testset "$(problem.name)" begin
            check_model(problem)
        end
    end
end

end
