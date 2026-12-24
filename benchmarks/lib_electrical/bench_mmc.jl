# 작업 312s·312t: Modular Multilevel Converter Arm·Leg·(Three-Phase)를 PC Simscape 기록 (docs/problems/312t-pc-probe.md)에
# 비교한다. BDF rtol 1e-8. 판정 (열마다 최대 크기로 나눈 오차, 신호가 바뀌는 시각의 기록 점은 뺌):
#   모든 사례 ≤ 1e-5. 예외 (값만 적고 한계를 따로 둠):
#   mm_blocked_pwm ≤ 3e-5: 처음 전류 1 A로 막힌 팔이 시작하는 순간의 Simscape 풀이 오차 (rtol 1e-7 기록).
#   mm_half_blocked v_arm ≤ 2e-3: 다이오드가 꺼지는 사건 (1.714 ms)이 기록 점과 겹친 한 점 (그 점의 전류는 6e-3 A로 같다).
module ElectricalMMCBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "mmc_fixtures.jl"))
using .ElectricalMMCFixtures

const LIMITS = Dict("mm_blocked_pwm" => Dict("default" => 3e-5), "mm_half_blocked" => Dict("v_arm_V" => 2e-3))

@testset "312t Electrical Modular Multilevel Converter" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8)
    for name in sort(collect(keys(MMC_CASES)))
        @testset "$name" begin
            errors = mmc_errors(name, solver)
            limits = get(LIMITS, name, Dict{String, Float64}())
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_MMC %s %s simscape=%.3e\n", name, column, errors[column])
                @test errors[column] <= get(limits, column, get(limits, "default", 1e-5))
            end
        end
    end
end

end
