# 작업 304c: Electrical Diode, SPICE Diode 모델 E1~E4를 기준해와 Simscape 기록에 비교한다.
module ElectricalDiodesBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("diodes_fixtures.jl")
using .ElectricalDiodesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 7.8e-10 (E3 BDF, 접합 용량)의 약 10배.
# E1, E2, E4는 대수식이라 5e-15 이하다.
const REFERENCE_LIMIT = 1e-8
# 구간 선형 다이오드 E1의 모드 바뀜 수 (2주기 × 켜짐·꺼짐·항복 진입·이탈).
const EVENT_COUNTS = Dict("E1" => 8, "E2" => 0, "E3" => 0, "E4" => 0)
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_diodes_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "304c Electrical 다이오드 E1~E4" begin
    for name in DIODE_CASE_NAMES
        @testset "$name" begin
            case = DIODE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = diode_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = diode_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = diode_relative_error(outputs, reference)
                @printf("ELECTRICAL_DIODES %s %s reference=%.3e events=%d\n", name, label, reference_error,
                    length(result.events))
                @test reference_error <= REFERENCE_LIMIT
                @test length(result.events) == EVENT_COUNTS[name]
                if simscape !== nothing
                    simscape_error = diode_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_DIODES %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
