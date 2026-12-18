# 작업 320a: Battery Equivalent Circuit 모델 E1~E3을 기준해와 Simscape 기록에 비교한다.
module ElectricalBatteryEquivalentCircuitBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("battery_equivalent_circuit_fixtures.jl")
using .ElectricalBatteryEquivalentCircuitFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 기준해는 따로 쓴 상태 식의 DOPRI5 rtol 1e-12. 관측 최대 4.9e-9 (E3 BDF)의 약 4배.
const REFERENCE_LIMIT = 2e-8
# Simscape 한계: 표 보간과 상태 식이 같으면 풀이기 허용 오차 수준이어야 한다 (CSV 아직 없음).
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_battery_equivalent_circuit_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "320a Battery Equivalent Circuit E1~E3" begin
    for name in BEC_CASE_NAMES
        @testset "$name" begin
            case = BEC_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = bec_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = bec_case_system(name)
            # 회로망 출력은 [단자 전압] (E3은 [전압, 온도])이다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = bec_relative_error(outputs, reference)
                @printf("BATTERY_EQUIVALENT_CIRCUIT %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = bec_relative_error(outputs, simscape)
                    @printf("BATTERY_EQUIVALENT_CIRCUIT %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
