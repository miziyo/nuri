# 작업 302: 스위치·퓨즈·계전기·SPICE 제어 스위치 모델 X1~X4를 기준해와 Simscape 기록에 비교한다.
module ElectricalSwitchesBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("switches_fixtures.jl")
using .ElectricalSwitchesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 7.6e-11 (X3 BDF, 코일 전류)의 약 100배.
# X1, X2, X4는 모드만 맞으면 대수식이라 오차가 2e-16 이하다.
const REFERENCE_LIMIT = 1e-8
# X2 퓨즈가 끊어지는 사건 시각의 허용 오차 [s].
const EVENT_LIMIT_S = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_switches_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "302 Electrical 스위치 X1~X4" begin
    for name in SWITCH_CASE_NAMES
        @testset "$name" begin
            case = SWITCH_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = switch_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = switch_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = switch_relative_error(outputs, reference)
                @printf("ELECTRICAL_SWITCHES %s %s reference=%.3e events=%d\n", name, label, reference_error,
                    length(result.events))
                @test reference_error <= REFERENCE_LIMIT
                if name == "X2"
                    @test length(result.events) == 1
                    @test abs(only(result.events).time_s - fuse_blow_time_s()) <= EVENT_LIMIT_S
                end
                if simscape !== nothing
                    simscape_error = switch_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_SWITCHES %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
