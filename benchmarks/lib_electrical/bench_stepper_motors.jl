# 작업 310d: Stepper Motor·Unipolar Stepper Motor 모델 S1~S3을 기준해와 Simscape 기록에 비교한다.
module ElectricalStepperMotorsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("stepper_motors_fixtures.jl")
using .ElectricalStepperMotorsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 4.2e-8 (S3 BDF)의 약 2.4배. ω가 작고 빠르게 흔들려 오차가 크다.
# 기준해는 문서 식의 DOPRI5 rtol 1e-12다.
const REFERENCE_LIMIT = 1e-7
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_stepper_motors_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310d Electrical Stepper Motor S1~S3" begin
    for name in STEPPER_CASE_NAMES
        @testset "$name" begin
            case = STEPPER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = stepper_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = stepper_case_system(name)
            # 회로망 출력은 [전류 센서들, ω, θ]다. 앞 두 전류와 ω만 비교한다.
            rows = stepper_output_rows(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = stepper_relative_error(outputs, reference)
                @printf("ELECTRICAL_STEPPER_MOTORS %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = stepper_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_STEPPER_MOTORS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
