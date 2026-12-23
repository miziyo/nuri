# 작업 310w: Transmission Line (Three-Phase) 모델 P1, S1을 기준해와 Simscape 기록에 비교한다.
module ElectricalTransmissionLineThreePhaseBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("transmission_line_three_phase_fixtures.jl")
using .ElectricalTransmissionLineThreePhaseFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10, atol 1e-12에서 관측한 최대 오차는 DOPRI5 1.2e-9 (P1, S1), BDF 3.1e-8 (S1)이다 (312h).
# 한계는 방법마다 그 약 2~3배다. 기준해는 따로 쓴 선형 회로 식을 행렬 지수로 정확히 푼 것이다 (fixture 주석).
# 312h에서 기생 저항 배치를 Simscape 식 (상마다 저항 하나 + 용량 행렬)으로 바꾸자 DOPRI5 오차가 3.8e-11에서 1.2e-9로
# 커졌다. 적분 오차다 (rtol 1e-12이면 1.2e-11로 준다).
const REFERENCE_LIMITS = Dict("DOPRI5" => 3e-9, "BDF" => 8e-8)
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_transmission_line_three_phase_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310w Electrical Transmission Line (Three-Phase) P1, S1" begin
    for name in LINE_CASE_NAMES
        @testset "$name" begin
            case = LINE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = line_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = line_case_system(name)
            # 회로망 출력은 [i_a, i_b, i_c]이다.
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = line_relative_error(outputs, reference)
                @printf("ELECTRICAL_TRANSMISSION_LINE %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = line_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_TRANSMISSION_LINE %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
