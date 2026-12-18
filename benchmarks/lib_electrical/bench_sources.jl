# 작업 301: 파형 원천 모델 W1~W3을 기준해와 Simscape 기록에 비교한다.
module ElectricalSourcesBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("sources_fixtures.jl")
using .ElectricalSourcesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
const RECORD_STEPS = 400
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 5.0e-9 (W3 DOPRI5)의 약 20배.
# W1, W2는 대수식이라 관측 오차가 2.3e-16이다.
const REFERENCE_LIMIT = 1e-7
# Simscape 한계: 블록 식이 같으면 두 풀이기 오차만 남는다.
const SIMSCAPE_LIMIT = 1e-5

# simscape_lib_electrical_sources.m이 PC에서 쓴 기록 (열: t, 출력). 없으면 nothing.
function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_sources_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "301 Electrical 파형 원천 W1~W3" begin
    for name in SOURCE_CASE_NAMES
        @testset "$name" begin
            stop_s = SOURCE_STOP_S
            times_s = collect(range(0.0, stop_s; length=RECORD_STEPS + 1))
            reference = source_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = source_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=stop_s, n_steps=RECORD_STEPS)
                outputs = result.outputs["net"]
                reference_error = source_relative_error(outputs, reference)
                @printf("ELECTRICAL_SOURCES %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = source_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_SOURCES %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
