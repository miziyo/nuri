# 작업 320c: Battery HIL 모델 H1~H3을 기준해와 Simscape 기록에 비교한다.
module ElectricalBatteryHILBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("battery_hil_fixtures.jl")
using .ElectricalBatteryHILFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 기준해는 커패시터 전지의 닫힌 꼴. 관측 최대 5.9e-9 (H1 BDF)의 약 3배.
const REFERENCE_LIMIT = 2e-8
# Simscape 한계: 표 보간과 상태 식이 같으면 풀이기 허용 오차 수준이어야 한다 (CSV 아직 없음).
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_battery_hil_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "320c Battery HIL H1~H3" begin
    for name in HIL_CASE_NAMES
        @testset "$name" begin
            case = HIL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = hil_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = hil_case_system(name)
            # 회로망 출력은 인터페이스 출력 순서 그대로다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = hil_relative_error(outputs, reference)
                @printf("BATTERY_HIL %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = hil_relative_error(outputs, simscape)
                    @printf("BATTERY_HIL %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
