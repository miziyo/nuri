# 작업 308a: 직류 브러시 전동기와 Machine Inertia 모델 D1~D7을 기준해와 Simscape 기록에 비교한다.
module ElectricalBrushedMotorsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("brushed_motors_fixtures.jl")
using .ElectricalBrushedMotorsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 4.9e-9 (D4 BDF)의 약 2배. 기준해는 DOPRI5 rtol 1e-12다.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_brushed_motors_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "308a Electrical 직류 브러시 전동기·Machine Inertia D1~D7" begin
    for name in MOTOR_CASE_NAMES
        @testset "$name" begin
            case = MOTOR_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = motor_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = motor_case_system(name)
            # 회로망 출력은 [전류, 각속도, 각] (D7은 [각속도, 각])이다. 각은 비교하지 않는다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = motor_relative_error(outputs, reference)
                @printf("ELECTRICAL_BRUSHED_MOTORS %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = motor_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_BRUSHED_MOTORS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
