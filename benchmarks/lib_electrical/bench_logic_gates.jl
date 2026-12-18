# 작업 305b: CMOS 논리 게이트와 Schmitt Trigger 모델 L1~L8을 기준해와 Simscape 기록에 비교한다.
module ElectricalLogicGatesBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("logic_gates_fixtures.jl")
using .ElectricalLogicGatesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: 닫힌 식 기준해. rtol 1e-10에서 관측한 최대 오차 6.9e-10 (L8 BDF)의 약 15배인 1e-8.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_logic_gates_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "305b Electrical CMOS 논리 게이트·Schmitt Trigger L1~L8" begin
    for name in LOGIC_CASE_NAMES
        @testset "$name" begin
            case = LOGIC_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = logic_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = logic_case_system(name)
            rows = 1:1
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = logic_relative_error(outputs, reference)
                @printf("ELECTRICAL_LOGIC_GATES %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = logic_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_LOGIC_GATES %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
