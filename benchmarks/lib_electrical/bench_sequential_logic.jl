# 작업 305c: D Flip-Flop, D Latch, S-R Latch 모델 S1~S4을 기준해와 Simscape 기록에 비교한다.
module ElectricalSequentialLogicBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("sequential_logic_fixtures.jl")
using .ElectricalSequentialLogicFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 닫힌 식 기준해. rtol 1e-10에서 관측한 최대 오차 (보고서 305c)보다 큰 1e-8.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5
# Simscape는 시작 조건을 풀 때 출력 용량 전압을 부하가 걸린 값 (V_OL R_L/(R_L + R_out))으로 맞춘다. Nuri는 매개변수
# V_OL에서 시작하므로 t = 0 기록 한 점은 비교에서 뺀다 (312h, 다음 점부터 같다).

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_sequential_logic_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "305c Electrical D Flip-Flop·D Latch·S-R Latch S1~S4" begin
    for name in SEQUENTIAL_CASE_NAMES
        @testset "$name" begin
            case = SEQUENTIAL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = sequential_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = sequential_case_system(name)
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = sequential_relative_error(outputs, reference)
                @printf("ELECTRICAL_SEQUENTIAL_LOGIC %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = sequential_relative_error(outputs[:, 2:end], simscape[:, 2:end])
                    @printf("ELECTRICAL_SEQUENTIAL_LOGIC %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
