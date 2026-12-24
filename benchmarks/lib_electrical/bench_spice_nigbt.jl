# 작업 312y: SPICE NIGBT (Hefner)를 PC Simscape 기록 8사례 (docs/problems/312s-pc-probe.md 4절)에 비교한다.
# BDF rtol 1e-8. 판정은 열마다 (최대 차이)/(기록 최대 크기), 원천이 꺾이는 시각과 t = 0의 기록 점은 뺀다.
# 스위칭 사례는 Simscape 시작 베이스 전하 (기록 t = 0의 Q)에서 시작한다 (nigbt_fixtures.jl).
# 한계 2e-4 (넓히지 않고 원인을 적는다, docs/reports/312y-electrical-spice-nigbt.md):
#   정적 사례 i_C 8.3e-5 (sn_out_6): PC가 식을 찾지 않은 전자-정공 산란 이동도 항 (0.03 %)과 V_ae 4e-5 차이.
#   sn_switch_tau v_GE 1.5e-4: Simscape 시작 v_bc가 0.0037 V (Nuri는 0에서 시작). Simscape 기록 허용 오차 1e-5~1e-4.
module ElectricalSpiceNIGBTBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "nigbt_fixtures.jl"))
using .ElectricalNIGBTFixtures

@testset "312y Electrical SPICE NIGBT" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    for name in sort(collect(keys(NIGBT_CASES)))
        @testset "$name" begin
            errors = nigbt_errors(name, solver)[1]
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_SPICE_NIGBT %s %s simscape=%.3e\n", name, column, errors[column])
                @test errors[column] <= 2e-4
            end
        end
    end
end

end
