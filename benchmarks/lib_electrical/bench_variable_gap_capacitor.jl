# 작업 310t: Variable Gap Capacitor 모델 V1, D1, I1을 기준해와 Simscape 기록에 비교한다.
module ElectricalVariableGapCapacitorBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("variable_gap_capacitor_fixtures.jl")
using .ElectricalVariableGapCapacitorFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10, atol 1e-20에서 관측한 최대 오차 4.0e-9 (V1·I1 BDF)의 약 2배. D1 BDF만 7.9e-8 (속도 행):
# 유전체 탄성 1e4 N/m로 고유 진동수가 1.6 kHz이고 감쇠비가 0.01이라 BDF가 진동 위상 오차를 남긴다 (DOPRI5는 1.5e-9).
# 기준해는 따로 쓴 (Q, x, v) 식을 DOPRI5 rtol 1e-12로 푼 것이다 (fixture 주석).
const REFERENCE_LIMIT = 8e-9
const STIFF_BDF_LIMIT = 1.6e-7
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_variable_gap_capacitor_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310t Electrical Variable Gap Capacitor V1, D1, I1" begin
    for name in GAP_CAPACITOR_CASE_NAMES
        @testset "$name" begin
            case = GAP_CAPACITOR_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = gap_capacitor_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = gap_capacitor_case_system(name)
            # 회로망 출력은 [전류, 속도, 위치] (전류 센서, 병진 운동 센서)이다.
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-20)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = gap_capacitor_relative_error(outputs, reference)
                @printf("ELECTRICAL_GAP_CAPACITOR %s %s reference=%.3e\n", name, label, reference_error)
                limit = name == "D1" && label == "BDF" ? STIFF_BDF_LIMIT : REFERENCE_LIMIT
                @test reference_error <= limit
                if simscape !== nothing
                    simscape_error = gap_capacitor_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_GAP_CAPACITOR %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
