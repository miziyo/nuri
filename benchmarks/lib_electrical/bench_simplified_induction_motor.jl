# 작업 312k: Simplified Induction Motor M1·M2를 기준해와 Simscape 기록에 비교한다.
module ElectricalSimplifiedInductionMotorBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("simplified_induction_motor_fixtures.jl")
using .ElectricalSimplifiedInductionMotorFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312k_$(MOTOR_CASES[name].record).csv")
    lines = readlines(path)
    rows = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    # 열: t, ω, 미끄럼, W, VAR, ...
    return rows[1, :], rows[2:5, :]
end

@testset "312k Electrical Simplified Induction Motor" begin
    for name in sort(collect(keys(MOTOR_CASES)))
        @testset "$name" begin
            times_s, simscape = simscape_outputs(name)
            stop_s = last(times_s)
            steps = length(times_s) - 1
            reference = motor_reference_outputs(name, times_s)
            for (label, method_type) in METHODS
                # M1은 동기 속도에 다가가 미끄럼이 아주 작다. rtol 1e-10이면 BDF가 1.6e-7까지 벌어진다.
                method = method_type(; relative_tolerance=1e-12, absolute_tolerance=1e-12)
                result = simulate(motor_case_system(name), method; t_end=stop_s, n_steps=steps)
                outputs = result.outputs["net"]
                reference_error = motor_relative_error(outputs, reference)
                simscape_error = motor_relative_error(outputs, simscape)
                @printf("ELECTRICAL_SIMPLIFIED_INDUCTION %s %s reference=%.3e simscape=%.3e\n", name, label,
                    reference_error, simscape_error)
                @test reference_error <= REFERENCE_LIMIT
                @test simscape_error <= SIMSCAPE_LIMIT
            end
        end
    end
end

end
