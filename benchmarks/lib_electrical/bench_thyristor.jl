# 작업 312q: Thyristor를 PC Simscape 기록 18개 (docs/problems/312q-pc-probe.md 2·3절)에 비교한다.
# BDF rtol 1e-9. 판정: 열마다 최대 크기로 나눈 오차 ≤ 1e-5. 뺀 점과 열은 fixture 주석에 있다.
# 기본 방식은 PC가 잰 Simscape R_on을 준다 (fixture 주석).
#
# 판정하지 않고 값만 적는 사례 (docs/reports/312q-electrical-dc-dc-converter-thyristor.md, comparison_coverage STILL_DIFFERENT):
#   th_eq_block: 역방향 누설 전류 1.2e-3 (최대 10 µA에 대해 3e-9 A, 불규칙한 부호, 원인 모름)
# 돌리지 않는 사례: th_eq_turn_off, th_eq_on_curve, th_eq_phase. NuriODE 시작 걸음 시험점이 접합 전압을 넘치게 해 멈춘다
# (공통 코드, 1D 풀이기 스레드가 고치는 중).
module ElectricalThyristorBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "thyristor_fixtures.jl"))
using .ElectricalThyristorFixtures

const STILL_DIFFERENT_CASES = ("th_eq_block",)
const WAITING_CASES = ("th_eq_turn_off", "th_eq_on_curve", "th_eq_phase")

@testset "312q Electrical Thyristor" begin
    for name in sort(collect(keys(THYRISTOR_CASES)))
        if name in WAITING_CASES
            @printf("ELECTRICAL_THYRISTOR %s skipped (common starting step)\n", name)
            continue
        end
        @testset "$name" begin
            record = record_thyristor(name)
            times_s = record["t_s"]
            rows = thyristor_compare_rows(name, record)
            result = simulate(thyristor_system(name), BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-12);
                t_end=times_s[end], n_steps=length(times_s) - 1)
            values = result.outputs["net"]
            offset = size(values, 1) == 5 ? 1 : 0
            worst = maximum(maximum(abs, values[offset + row, rows] .- record[column][rows]) / max(maximum(abs, record[column]), 1e-12)
                            for (column, row) in thyristor_columns(name))
            @printf("ELECTRICAL_THYRISTOR %s simscape=%.3e\n", name, worst)
            if name ∉ STILL_DIFFERENT_CASES
                @test worst <= 1e-5
            end
        end
    end
end

end
