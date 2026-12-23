# 작업 304b: 게이트 구동기, Current Limiter, Optocoupler 모델 B1~B4를 기준해와 Simscape 기록에 비교한다.
module ElectricalDriversLimitersBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("drivers_limiters_fixtures.jl")
using .ElectricalDriversLimitersFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF))
# 기준해 한계: rtol 1e-10에서 관측한 최대 오차 2.2e-9 (B3 DOPRI5, 열 포트 온도)의 약 5배.
# B4는 대수식이라 4e-15 이하다.
const REFERENCE_LIMIT = 1e-8
# 구동기 출력이 바뀌는 수: B1 3 ms 동안 3주기 × 2 × 2 (입력 문턱과 지연 끝), B2는 그 두 배.
# B2는 시작 시각에 이미 입력이 논리 1 위라 위 구동기가 처음부터 켜져 있다 (켜짐 지연 사건 하나가 없다).
const EVENT_COUNTS = Dict("B1" => 12, "B2" => 23, "B3" => 0, "B4" => 0)
const SIMSCAPE_LIMIT = 1e-5

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_drivers_limiters_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "304b Electrical 구동기·제한기 B1~B4" begin
    for name in DRIVER_CASE_NAMES
        @testset "$name" begin
            case = DRIVER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = driver_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = driver_case_system(name)
            for (label, method_type) in METHODS
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = driver_relative_error(outputs, reference)
                @printf("ELECTRICAL_DRIVERS_LIMITERS %s %s reference=%.3e events=%d\n", name, label, reference_error,
                    length(result.events))
                @test reference_error <= REFERENCE_LIMIT
                @test length(result.events) == EVENT_COUNTS[name]
                if simscape !== nothing
                    simscape_error = driver_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_DRIVERS_LIMITERS %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
