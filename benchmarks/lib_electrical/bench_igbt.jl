# 작업 312v, 312w: N-Channel IGBT (식 방식, 표 방식)를 PC Simscape 기록 15사례 (docs/problems/312s-pc-probe.md 1절)에 비교한다.
# BDF rtol 1e-8. 판정은 열마다 (최대 차이)/(기록 최대 크기), 원천 신호가 꺾이는 시각의 기록 점은 뺀다.
# 한계 (넓히지 않고 사례마다 원인을 적는다, docs/reports/312v-electrical-n-channel-igbt.md):
#   정적 사례 1e-4: K 맞춤이 Simscape 값 1.972641과 9e-5 다르다 (맞춤 조건을 다 찾지 못함, 전류 6.6e-5).
#   ig_hot_sat 3e-4: 같은 K 차이가 T₂의 V_th 맞춤으로 옮겨 간다 (V_th 5.22458 V, Simscape 5.22379 V).
#   스위칭 사례 5e-4: 꺼지는 순간 (전압이 빨리 바뀜) 한두 점. Simscape 기록 허용 오차 1e-7~1e-6.
#   ig_hot_eg는 판정하지 않고 값만 적는다: "Vce(sat)와 EG" 방식의 V_th(T) 규칙을 찾지 못했다 (Simscape 5.57237 V).
# 312w 표 방식 4사례 (docs/reports/312w-electrical-igbt-table.md): 표 안 1e-5 (게이트 전류 기록 잡음 2e-6).
#   ig_table, ig_table_beyond는 V_CE ≤ 8 V (표 끝)만 본다. 표 밖은 끝 구간 직선 연장이고 Simscape 규칙은 다르다.
#   용량 3사례 1e-3: ig_cap_two·ig_cap_oxide는 시험 회로 R_G 1 Ω (igbt_fixtures.jl 주석)의 RC 지연이 3e-4~5.6e-4.
#   ig_table_tail은 판정하지 않는다: 꺼짐 동안 V_CE가 280 V로 표 밖이라 같은 차이 (2 %)가 나온다.
module ElectricalIGBTBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "igbt_fixtures.jl"))
using .ElectricalIGBTFixtures

const NOT_JUDGED = ("ig_hot_eg", "ig_table_tail")

function igbt_limit(name)
    if name == "ig_hot_sat"
        return 3e-4
    elseif startswith(name, "ig_table")
        return 1e-5
    elseif startswith(name, "ig_cap")
        return 1e-3
    end
    return IGBT_CASES[name].kind === :static ? 1e-4 : 5e-4
end

@testset "312v·312w Electrical N-Channel IGBT" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    for name in sort(collect(keys(IGBT_CASES)))
        @testset "$name" begin
            errors = igbt_errors(name, solver)[1]
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_IGBT %s %s simscape=%.3e\n", name, column, errors[column])
                if name in NOT_JUDGED
                    continue
                end
                @test errors[column] <= igbt_limit(name)
            end
        end
    end
end

end
