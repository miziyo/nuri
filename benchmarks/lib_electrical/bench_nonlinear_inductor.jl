# 작업 310g: Nonlinear Inductor 모델 N1~N4를 기준해와 Simscape 기록에 비교한다.
module ElectricalNonlinearInductorBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("nonlinear_inductor_fixtures.jl")
using .ElectricalNonlinearInductorFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 관측 최대 4.0e-10 (N3 BDF)의 25배. 절대 허용 오차는 경우별 1e-17 (자속 1e-5 Wb 크기)이다.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_nonlinear_inductor_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310g Electrical Nonlinear Inductor N1~N4" begin
    for name in INDUCTOR_CASE_NAMES
        @testset "$name" begin
            case = INDUCTOR_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = inductor_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = inductor_case_system(name)
            # 회로망 출력은 [단자 전류]다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=case.absolute_tolerance)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = inductor_relative_error(outputs, reference)
                @printf("ELECTRICAL_NONLINEAR_INDUCTOR %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = inductor_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_NONLINEAR_INDUCTOR %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
