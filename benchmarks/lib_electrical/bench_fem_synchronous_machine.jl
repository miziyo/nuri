# 작업 313c: FEM-Parameterized Synchronous Machine을 PC Simscape 기록 3사례 (docs/problems/313c-pc-probe.md 4절)에 비교한다.
# 오차는 열마다 (최대 차이)/(기록 최대 크기, 1 이상)다. 기록은 가변 간격 (허용 오차 1e-7), 12자리다. 기록 전류와 기울기를
# 부품 식에 넣는다 (fem_synchronous_fixtures.jl 머리글). 판정: 1e-7.
# 계자 전압은 측정 문서 8절 권장안 (∂λ_f/∂θ를 1/3 주기로 접음)과 Simscape가 같은 각 (한 주기로 접은 각 ≤ 45도)만 판정한다.
# 나머지 각의 차이는 참고로 찍는다 (excluded=…).
module ElectricalFEMSynchronousBenchmark

using NuriNetwork
using Printf
using Test

include(joinpath(@__DIR__, "fem_synchronous_fixtures.jl"))
using .ElectricalFEMSynchronousFixtures

const LIMIT = 1e-7

@testset "313c Electrical FEM-Parameterized Synchronous Machine" begin
    for name in sort(collect(keys(FEM_SYNCHRONOUS_CASES)))
        @testset "$name" begin
            errors, values, record, compared = fem_synchronous_replay_errors(name)
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_FEM_SYNCHRONOUS %s %s simscape=%.3e limit=%.0e\n", name, column, errors[column],
                    LIMIT)
                @test errors[column] <= LIMIT
            end
            excluded = maximum(abs, values["vf_V"] .- record["vf_V"])
            @printf("ELECTRICAL_FEM_SYNCHRONOUS %s vf_V compared=%d/%d excluded=%.3e V (8절 권장안 영역)\n", name,
                compared, length(record["t_s"]), excluded)
        end
    end
end

end
