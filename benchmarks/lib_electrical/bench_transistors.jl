# 작업 304d: 트랜지스터 6종 모델 Q1~Q6를 기준해와 Simscape 기록에 비교한다.
module ElectricalTransistorsBenchmark

using NuriODE: BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("transistors_fixtures.jl")
using .ElectricalTransistorsFixtures

# 단자 용량과 작은 단자 저항 때문에 ns 시간 상수가 있어서 강성 방법만 쓴다.
const METHODS = (("BDF", BDF), ("NDF", NDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 1.0e-10 (Q1 NDF)의 약 100배. 기준해 자체가 NDF rtol 1e-12와
# 차분 야코비안 Newton이라 여유를 크게 두었다.
const REFERENCE_LIMIT = 1e-8
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_transistors_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "304d Electrical 트랜지스터 Q1~Q6" begin
    for name in TRANSISTOR_CASE_NAMES
        @testset "$name" begin
            case = TRANSISTOR_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = transistor_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = transistor_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = transistor_relative_error(outputs, reference)
                @printf("ELECTRICAL_TRANSISTORS %s %s reference=%.3e events=%d\n", name, label, reference_error,
                    length(result.events))
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = transistor_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_TRANSISTORS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
