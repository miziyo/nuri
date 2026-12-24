# 작업 313c: FEM-Parameterized PMSM을 PC Simscape 기록 14사례 (docs/problems/313c-pc-probe.md 3절)에 비교한다.
# 오차는 열마다 (최대 차이)/(기록 최대 크기, 1 이상)다. 기록은 가변 간격 (허용 오차 1e-7), 12자리다.
# - 전류원 사례 13개: 기록 전류·기울기를 부품 식에 넣는다 (fem_pmsm_fixtures.jl 머리글). 판정 1e-7.
# - fp_2d_sine: 회로망을 BDF (rtol 1e-8)로 푼다. 판정 1e-6.
# - fp_dq_smooth: 판정에서 뺀다. 표가 (i_d, i_q)에 대해 쌍선형인 토크 표를 격자 각 (t = 0, θ = 0)에서 읽은 값도 기록과
#   1.5e-3 N·m 다르다 (어떤 보간이든 격자 각에서는 표 함수의 값을 낸다). 측정 문서 9절도 이 CSV는 비교하지 않았다.
module ElectricalFEMPMSMBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "fem_pmsm_fixtures.jl"))
using .ElectricalFEMPMSMFixtures

const REPLAY_LIMIT = 1e-7
const SINE_LIMIT = 1e-6
const UNJUDGED = ("fp_dq_smooth",)

@testset "313c Electrical FEM-Parameterized PMSM" begin
    for name in sort(collect(keys(FEM_PMSM_CASES)))
        @testset "$name" begin
            errors = fem_pmsm_replay_errors(name)[1]
            for column in sort(collect(keys(errors)))
                judged = name ∉ UNJUDGED
                @printf("ELECTRICAL_FEM_PMSM %s %s simscape=%.3e limit=%s\n", name, column, errors[column],
                    judged ? @sprintf("%.0e", REPLAY_LIMIT) : "판정 제외")
                if judged
                    @test errors[column] <= REPLAY_LIMIT
                end
            end
        end
    end
    @testset "fp_2d_sine" begin
        solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
        errors = fem_pmsm_sine_errors(solver)[1]
        for column in sort(collect(keys(errors)))
            @printf("ELECTRICAL_FEM_PMSM fp_2d_sine %s simscape=%.3e limit=%.0e\n", column, errors[column], SINE_LIMIT)
            @test errors[column] <= SINE_LIMIT
        end
    end
end

end
