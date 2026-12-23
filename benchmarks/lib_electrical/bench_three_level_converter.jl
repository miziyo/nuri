# 작업 311g: Three-Level Converter (Three-Phase) 모델 T1, T2를 기준해와 Simscape 기록에 비교한다.
module ElectricalThreeLevelConverterBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("three_level_converter_fixtures.jl")
using .ElectricalThreeLevelConverterFixtures

# DOPRI5 최대 걸음은 0.1 ms (311d·311f와 같은 까닭: 짧은 다이오드 사건을 놓치지 않게).
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12,
    maximum_step_s=1e-4)), ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 1.6e-11 (T2), BDF 4.2e-10 (T2)이고 한계는 그 약 2배다. 기준해는 311f와 같은
# 연결표 엔진 (구간 아핀 식 + 행렬 지수 + 다이오드 사건 이분법)이다 (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 3.5e-11, "BDF" => 8.5e-10)
# Simscape (R2026a) 기록: 관측 최대 4.7e-10 (T2 DOPRI5). T1은 블록 + Twelve-Pulse Gate Multiplexer, T2는 블록에
# "보호 다이오드 없음" 선택지가 없어 Foundation 스위치 12 + 다이오드 6으로 조립한 회로다 (블록 검증이 아님).
const SIMSCAPE_LIMIT = 1e-9

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_three_level_converter_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311g Electrical Three-Level Converter (Three-Phase) T1, T2" begin
    for name in LEVEL_CASE_NAMES
        @testset "$name" begin
            case = LEVEL_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = level_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = level_case_system(name)
            # 회로망 출력은 [+ 원천 전류, a상 부하 전류]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = level_relative_error(outputs, reference)
                @printf("ELECTRICAL_THREE_LEVEL_CONVERTER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = level_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_THREE_LEVEL_CONVERTER %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
