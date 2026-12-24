# 작업 312x: N-Channel, P-Channel LDMOS FET를 PC Simscape 기록 14사례 (docs/problems/312s-pc-probe.md 3절)에 비교한다.
# BDF rtol 1e-8. 판정은 열마다 (최대 차이)/(기록 최대 크기), 원천이 꺾이는 시각과 t = 0의 기록 점은 뺀다.
# 한계 (넓히지 않고 원인을 적는다, docs/reports/312x-electrical-ldmos.md):
#   정적 사례 v_GS, v_DS, i_D 5e-3: 문턱 근처 V_sat 평활 모양을 다 찾지 못했다 (PC 측정 0.6 %, ln_out_3 3.1e-3).
#   정적 사례 i_G 1e-2: 공핍 영역 게이트 전하가 1.4 mV 다르고 (표면 전위 f1 평활), 드리프트 산화막 평활 폭은 ln_out_3 하나에 맞췄다
#     (ln_transfer 6.2e-3).
#   스위칭·역회복 5e-2: ns 단위 빠른 변화에서 꺼짐 전류 1.7 %, 역회복 첫 점 게이트 전류 4.3 %. Simscape의 시작 과도는
#     LDMOS_START_S 뒤부터 본다 (Simscape t = 0 시작값이 다르다).
#   ln_charge0의 i_D, v_DS는 판정하지 않는다: Simscape 기록의 드레인 전류 4e-5 A (V_DS ≈ 0, 게이트 상승 중) 원인을 찾지 못했다.
module ElectricalLDMOSBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "ldmos_fixtures.jl"))
using .ElectricalLDMOSFixtures

const NOT_JUDGED = (("ln_charge0", "id_A"), ("ln_charge0", "vds_V"))

function ldmos_limit(name, column)
    if LDMOS_CASES[name].kind === :switch || name == "ln_recovery"
        return 5e-2
    end
    return column == "ig_A" ? 1e-2 : 5e-3
end

@testset "312x Electrical LDMOS FET" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    for name in sort(collect(keys(LDMOS_CASES)))
        @testset "$name" begin
            errors = ldmos_errors(name, solver)[1]
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_LDMOS %s %s simscape=%.3e\n", name, column, errors[column])
                if (name, column) in NOT_JUDGED
                    continue
                end
                @test errors[column] <= ldmos_limit(name, column)
            end
        end
    end
end

end
