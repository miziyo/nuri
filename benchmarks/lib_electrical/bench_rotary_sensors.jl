# 작업 303d: 회전 위치 센서 모델 R1~R4를 기준해와 Simscape 기록에 비교한다.
module ElectricalRotarySensorsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("rotary_sensors_fixtures.jl")
using .ElectricalRotarySensorsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 3.0e-9 (R2 BDF, Resolver 인덕턴스 식)의 약 10배.
# R1, R3, R4는 각도의 닫힌 식이라 1.6e-13 이하다.
const REFERENCE_LIMIT = 3e-8
# R3 엔코더의 1.5 s 동안 출력 바뀜 수 (A·B 11번, Z 3번). 축은 θ_off = 0.3 rad에서 시작한다 (Simscape).
const R3_EVENT_COUNT = 14
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_rotary_sensors_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "303d Electrical 회전 위치 센서 R1~R4" begin
    for name in ROTARY_CASE_NAMES
        @testset "$name" begin
            case = ROTARY_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = rotary_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = rotary_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = rotary_relative_error(outputs, reference)
                @printf("ELECTRICAL_ROTARY_SENSORS %s %s reference=%.3e events=%d\n", name, label, reference_error,
                    length(result.events))
                @test reference_error <= REFERENCE_LIMIT
                if name == "R3"
                    @test length(result.events) == R3_EVENT_COUNT
                end
                if simscape !== nothing
                    simscape_error = rotary_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_ROTARY_SENSORS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
