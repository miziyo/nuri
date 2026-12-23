# 작업 311m: Average-Value Chopper 모델 H1~H5를 기준해와 Simscape 기록에 비교한다.
module ElectricalAverageValueChopperBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("average_value_chopper_fixtures.jl")
using .ElectricalAverageValueChopperFixtures

# 대수 모델이라 걸음 제한이 필요 없다 (모드 전환은 i₂ 감시 함수 사건).
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 2e-16 (반올림)이고 한계는 여유를 둔 값이다. 기준해는 닫힌 식이다
# (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 1e-12, "BDF" => 1e-12)
# Simscape (R2026a) 기록과의 최대 오차는 7.0e-15다 (PC 실행).
const SIMSCAPE_LIMIT = 1e-13

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_average_value_chopper_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311m Electrical Average-Value Chopper H1-H5" begin
    for name in AVERAGE_CHOPPER_CASE_NAMES
        @testset "$name" begin
            case = AVERAGE_CHOPPER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = average_chopper_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = average_chopper_case_system(name)
            # 회로망 출력은 [i₁, v₂]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = average_chopper_relative_error(outputs, reference)
                @printf("ELECTRICAL_AVERAGE_VALUE_CHOPPER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = average_chopper_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_AVERAGE_VALUE_CHOPPER %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
