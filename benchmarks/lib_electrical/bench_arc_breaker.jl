# 작업 310k: Circuit Breaker (with arc) 모델 A1~A2을 기준해와 Simscape 기록에 비교한다.
module ElectricalArcBreakerBenchmark

using NuriODE: BDF
using NuriSystem: simulate
using Printf
using Test

include("arc_breaker_fixtures.jl")
using .ElectricalArcBreakerFixtures

# 닫힌 차단기 (g₀ 1e4 S)와 1 µF 커패시터의 시간 상수 C/g₀ = 1e-10 s라 강성이다: BDF만 쓴다.
const METHODS = (("BDF", BDF),)
# 기준해 한계: 기준해는 따로 쓴 상태 식의 BDF rtol 1e-12. 관측 최대 3.2e-8 (A1)의 약 3배.
# 아크가 꺼지는 순간 (x가 1/τ 속도로 줄어듦) 걸음 제어 차이가 남는다.
const REFERENCE_LIMIT = 1e-7
# Simscape 한계: 표 보간과 상태 식이 같으면 풀이기 허용 오차 수준이어야 한다 (CSV 아직 없음).
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_arc_breaker_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "310k Electrical Circuit Breaker (with arc) A1~A2" begin
    for name in ARC_BREAKER_CASE_NAMES
        @testset "$name" begin
            case = ARC_BREAKER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = arc_breaker_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = arc_breaker_case_system(name)
            # 회로망 출력은 [인덕터 전류, 차단기 전압]이다.
            rows = 1:size(reference, 1)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"][rows, :]
                reference_error = arc_breaker_relative_error(outputs, reference)
                @printf("ELECTRICAL_ARC_BREAKER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMIT
                if simscape !== nothing
                    simscape_error = arc_breaker_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_ARC_BREAKER %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
