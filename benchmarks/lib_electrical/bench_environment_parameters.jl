# 작업 313e: Environment Parameters와 SPICE 부품을 PC Simscape 기록 6사례 (docs/problems/313c-pc-probe.md 7절)에 비교한다.
# BDF rtol 1e-10. 판정: 전압 최대 차이 1e-12 V, 소자 전류는 점마다 상대 차이 (|Nuri − 기록|/|기록|) 최댓값 1e-9.
# Simscape 기록의 허용 오차는 rtol 1e-9이고 PC 검산 (독립 식)의 상대 차이는 4.3e-11이다.
module ElectricalEnvironmentParametersBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "environment_fixtures.jl"))
using .ElectricalEnvironmentFixtures

@testset "313e Electrical Environment Parameters" begin
    solver = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-14)
    for name in sort(collect(keys(ENVIRONMENT_CASES)))
        @testset "$name" begin
            errors = environment_errors(name, solver)[1]
            @printf("ELECTRICAL_ENVIRONMENT %s voltage=%.3e current_relative=%.3e\n", name, errors.voltage_V,
                errors.current)
            @test errors.voltage_V <= 1e-12
            @test errors.current <= 1e-9
        end
    end
end

end
