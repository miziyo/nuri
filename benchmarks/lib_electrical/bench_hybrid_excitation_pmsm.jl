# 작업 312z: Hybrid Excitation PMSM을 PC Simscape 기록 3사례 (docs/problems/312z-pc-probe.md 3절)에 비교한다. BDF rtol 1e-8.
# 오차는 열마다 (최대 차이)/(기록 최대 크기, 1 이상)다. 기록은 가변 간격 (허용 오차 1e-8)이다. 판정: 1e-6.
module ElectricalHybridExcitationBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "hybrid_excitation_pmsm_fixtures.jl"))
using .ElectricalHybridExcitationFixtures

const LIMIT = 1e-6

@testset "312z Electrical Hybrid Excitation PMSM" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    for name in sort(collect(keys(HESM_CASES)))
        @testset "$name" begin
            errors = hesm_errors(name, solver)[1]
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_HYBRID_EXCITATION_PMSM %s %s simscape=%.3e limit=%.0e\n", name, column,
                    errors[column], LIMIT)
                @test errors[column] <= LIMIT
            end
        end
    end
end

end
