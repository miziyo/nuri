# 작업 311n: Timer 비안정 회로 T1·T2를 기준해와 Simscape 기록에 비교한다.
module ElectricalTimerBenchmark

using NuriODE: DormandPrince, BDF
using NuriSystem: simulate
using Printf
using Test

include("timer_fixtures.jl")
using .ElectricalTimerFixtures

# 모드 전환은 감시 함수 사건이고 지연 상태 u는 τ = 10 µs다.
const METHODS = (("DOPRI5", () -> DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)),
    ("BDF", () -> BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)))
# 기준해 한계: 관측한 최대 오차는 DOPRI5 5.3e-9, BDF 3.3e-7이다. 가장 큰 오차는 출력이 움직이는 짧은 구간의
# 기록점에서 난다 (출력 기울기 약 1e6 V/s라 사건 시각 차 1e-12 s가 1e-6 V). 기준해는 사건을 이분법으로 찾은 DOPRI5
# (rtol 1e-12) 풀이다 (fixture 주석).
const REFERENCE_LIMITS = Dict("DOPRI5" => 1e-8, "BDF" => 1e-6)
# Simscape (R2026a) 기록과 기준해의 차이는 T1 2.6e-8, T2 1.3e-8이다 (PC 실행). 한계는 BDF 오차를 더한 값이다.
const SIMSCAPE_LIMIT = 1e-6

function simscape_outputs(name, times_s)
    path = joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_timer_$(name).csv")
    if !isfile(path)
        return nothing
    end
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)[2:end]]
    records = reduce(hcat, rows)
    @test records[1, :] ≈ times_s
    return records[2:end, :]
end

@testset "311n Electrical Timer T1-T2" begin
    for name in TIMER_CASE_NAMES
        @testset "$name" begin
            case = TIMER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = timer_reference_outputs(name, times_s)
            simscape = simscape_outputs(name, times_s)
            system = timer_case_system(name)
            # 회로망 출력은 [v_c, v_OUT]이다.
            for (label, make_method) in METHODS
                result = simulate(system, make_method(); t_end=case.stop_s, n_steps=case.steps)
                outputs = result.outputs["net"]
                reference_error = timer_relative_error(outputs, reference)
                @printf("ELECTRICAL_TIMER %s %s reference=%.3e\n", name, label, reference_error)
                @test reference_error <= REFERENCE_LIMITS[label]
                if simscape !== nothing
                    simscape_error = timer_relative_error(outputs, simscape)
                    @printf("ELECTRICAL_TIMER %s %s simscape=%.3e\n", name, label, simscape_error)
                    @test simscape_error <= SIMSCAPE_LIMIT
                end
            end
        end
    end
end

end
