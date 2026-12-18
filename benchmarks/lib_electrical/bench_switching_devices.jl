# 작업 304a: 이상 스위칭 반도체 모델 D1~D4를 기준해와 Simscape 기록에 비교한다.
module ElectricalSwitchingDevicesBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("switching_devices_fixtures.jl")
using .ElectricalSwitchingDevicesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 모든 모델이 모드만 맞으면 대수식이라 관측 오차가 1.5e-16 이하다. 한계는 모드 하나만 어긋나도 실패하도록 둔다.
const REFERENCE_LIMIT = 1e-12
# 기간 동안의 모드 바뀜 수 (D1: 켜짐·꺼짐 2주기, D2: 200 Hz 게이트 2주기 × 세 소자, D3: GTO 2주기, D4: 위·아래 2주기).
const EVENT_COUNTS = Dict("D1" => 4, "D2" => 12, "D3" => 4, "D4" => 8)
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_switching_devices_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "304a Electrical 이상 스위칭 반도체 D1~D4" begin
    for name in DEVICE_CASE_NAMES
        @testset "$name" begin
            case = DEVICE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = device_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = device_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = device_relative_error(outputs, reference)
                @printf("ELECTRICAL_SWITCHING_DEVICES %s %s reference=%.3e events=%d\n", name, label, reference_error,
                    length(result.events))
                @test reference_error <= REFERENCE_LIMIT
                @test length(result.events) == EVENT_COUNTS[name]
                if simscape !== nothing
                    simscape_error = device_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_SWITCHING_DEVICES %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
