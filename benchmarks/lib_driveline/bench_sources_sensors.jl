# 작업 201: Driveline 사인·잡음 원천과 일률 센서 모델 P1~P8을 기준해와 Simscape 기록에 비교한다.
module DrivelineSourcesSensorsBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("sources_sensors_fixtures.jl")
using .DrivelineSourcesSensorsFixtures: CASE_NAMES, CASES, case_system, reference_outputs, relative_error

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
const RECORD_STEPS = 100
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 2.2e-8 (P4 BDF)의 약 5배.
const REFERENCE_LIMIT = 1e-7
# Simscape 한계. 잡음 원천은 난수열이 달라 사인 원천 (P1~P4)만 비교한다.
const SIMSCAPE_LIMIT = 1e-5
const SIMSCAPE_CASES = ("P1", "P2", "P3", "P4")

# simscape_lib_driveline_sources_sensors.m이 PC에서 쓴 기록 (열: t, 속도, 위치, 일률). 없으면 nothing.
function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_driveline_sources_sensors_$(name).csv")
    if name ∉ SIMSCAPE_CASES || !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:4, :]
end

@testset "201 Driveline 원천·일률 센서 P1~P8" begin
    for name in CASE_NAMES
        @testset "$name" begin
            stop_s = CASES[name].stop_s
            times_s = collect(range(0.0, stop_s; length=RECORD_STEPS + 1))
            reference = reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=stop_s, n_steps=RECORD_STEPS)
                outputs = result.outputs["net"]
                reference_error = relative_error(outputs, reference)
                @printf("DRIVELINE_SOURCES %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = relative_error(outputs, simscape)
                    @printf("DRIVELINE_SOURCES %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
