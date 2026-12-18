# 작업 303e: 신호형 센서 모델 S1~S4를 기준해와 Simscape 기록에 비교한다.
module ElectricalSignalSensorsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("signal_sensors_fixtures.jl")
using .ElectricalSignalSensorsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 1.5e-9 (S3 BDF, 가속도계 1차 지연)의 약 7배.
# S1, S4는 대수식이라 2e-16 이하다.
const REFERENCE_LIMIT = 1e-8
# S4 근접 센서 두 개의 1 s 동안 감지 바뀜 수.
const S4_EVENT_COUNT = 8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_signal_sensors_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "303e Electrical 신호형 센서 S1~S4" begin
    for name in SIGNAL_CASE_NAMES
        @testset "$name" begin
            case = SIGNAL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = signal_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = signal_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = signal_relative_error(outputs, reference)
                @printf("ELECTRICAL_SIGNAL_SENSORS %s %s reference=%.3e events=%d\n", name, label, reference_error,
                    length(result.events))
                @test reference_error <= REFERENCE_LIMIT
                if name == "S4"
                    @test length(result.events) == S4_EVENT_COUNT
                end
                if simscape !== nothing
                    simscape_error = signal_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_SIGNAL_SENSORS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
