# 작업 313a: Piezo Linear·Rotary Actuator를 PC Simscape 기록 11사례 (docs/problems/312z-pc-probe.md 5절)에 비교한다.
# BDF rtol 1e-12, atol 1e-14. 판정 (모든 기록 점의 최대 차이):
# - 속도를 정한 9사례: 전류 실효값 ≤ 1e-9 A, 힘 (토크) ≤ 1e-9, 속도 ≤ 1e-9 (기록 크기 0.24 A, 1.5 N·m).
# - 축이 자유인 pz_l_free, pz_r_free: 전류 ≤ 1e-8 A, 속도 ≤ 5e-7 × 기록 최대 속도. 속도 차이는 풀이기 허용 오차를
#   줄여도 그대로라 (rtol 1e-10과 1e-12에서 같다) Simscape 쪽 (rtol 1e-7) 적분 오차다. 전압을 켜고 끄는 두 시각의 점은
#   뺀다 (Nuri는 사건 직전 값, Simscape는 사건 직후 값을 적는다).
module ElectricalPiezoActuatorBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "piezo_actuator_fixtures.jl"))
using .ElectricalPiezoActuatorFixtures

function piezo_limit(name, column, record)
    if endswith(name, "_free")
        if startswith(column, "speed")
            return 5e-7 * maximum(abs, record[column])
        end
        return 1e-8
    end
    return 1e-9
end

@testset "313a Electrical Piezo Actuator" begin
    solver = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    for name in sort(collect(keys(PIEZO_ACTUATOR_CASES)))
        @testset "$name" begin
            errors, values, record = piezo_actuator_errors(name, solver)
            for column in sort(collect(keys(errors)))
                limit = piezo_limit(name, column, record)
                @printf("ELECTRICAL_PIEZO_ACTUATOR %s %s simscape=%.3e limit=%.1e\n", name, column, errors[column],
                    limit)
                @test errors[column] <= limit
            end
        end
    end
end

end
