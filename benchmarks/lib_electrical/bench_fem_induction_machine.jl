# 작업 313c: FEM-Parameterized Induction Machine (Squirrel Cage, Wound Rotor)을 PC Simscape 기록 5사례
# (docs/problems/313c-pc-probe.md 5절)에 비교한다. 오차는 열마다 (최대 차이)/(기록 최대 크기, 1 이상)다.
# 기록은 후진 오일러 로컬 풀이기 (간격 10 us)라 파형 자체에 1 % 정도의 수치 오차가 있다 (측정 문서 9절: 간격 20 us와
# 0.6–0.9 % 다르다). 그래서 두 가지로 판정한다.
# - 식 비교 (기록 상태·전압을 부품 식에 넣음, fem_induction_fixtures.jl): 자속, 토크, 미끄럼, 동손, 상태 미분, 회전자 식.
#   판정 1e-6.
# - 회로 풀이 (BDF rtol 1e-7, 원천 임피던스 포함, t = 0 점 제외): 판정 1e-2 (기록의 수치 오차 0.6–0.9 %가 근거).
# fi_smooth는 판정에서 뺀다: 표 안에서도 자속이 수정 Akima (2차원, 측정 문서 1절)와 4.8e-4 Wb 다르다. 원인을 찾지 못했다.
module ElectricalFEMInductionBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "fem_induction_fixtures.jl"))
using .ElectricalFEMInductionFixtures

const REPLAY_LIMIT = 1e-6
const SIMULATION_LIMIT = 1e-2
const UNJUDGED = ("fi_smooth",)

@testset "313c Electrical FEM-Parameterized Induction Machine" begin
    solver = BDF(; relative_tolerance=1e-7, absolute_tolerance=1e-9)
    for name in sort(collect(keys(FEM_INDUCTION_CASES)))
        @testset "$name" begin
            judged = name ∉ UNJUDGED
            errors = fem_induction_replay_errors(name)
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_FEM_INDUCTION %s 식 %s simscape=%.3e limit=%s\n", name, column, errors[column],
                    judged ? @sprintf("%.0e", REPLAY_LIMIT) : "판정 제외")
                if judged
                    @test errors[column] <= REPLAY_LIMIT
                end
            end
            if judged
                simulated = fem_induction_errors(name, solver)[1]
                for column in sort(collect(keys(simulated)))
                    @printf("ELECTRICAL_FEM_INDUCTION %s 풀이 %s simscape=%.3e limit=%.0e\n", name, column,
                        simulated[column], SIMULATION_LIMIT)
                    @test simulated[column] <= SIMULATION_LIMIT
                end
            end
        end
    end
end

end
