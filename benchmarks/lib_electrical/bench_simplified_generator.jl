# 작업 312z: Simplified Generator를 PC Simscape 기록 4사례 (docs/problems/312z-pc-probe.md 2절)에 비교한다. BDF rtol 1e-8.
# 오차는 열마다 (최대 차이)/(기록 최대 크기)이고, 각 θ만 절대 차이 [rad]다. 기록은 가변 간격 (허용 오차 1e-7)이다.
# 판정: 1e-5. 축 토크와 기계 전력 p_m은 5e-5다: 축을 이상 각속도 원천에 바로 달 수 없어 (종속 상태) 1e8 N·m·s/rad 감쇠기로
# 이었고, 그 τ = T_e + J dω/dt에 남는 J dω/dt (시정수 J/B = 1e-8 s)가 무부하 사례에서 상대 3e-5다.
module ElectricalSimplifiedGeneratorBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "simplified_generator_fixtures.jl"))
using .ElectricalSimplifiedGeneratorFixtures

limit(column) = column in ("shaft_torque_Nm", "mechanical_power_pu") ? 5e-5 : 1e-5

@testset "312z Electrical Simplified Generator" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    for name in sort(collect(keys(GENERATOR_CASES)))
        @testset "$name" begin
            errors = generator_errors(name, solver)[1]
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_SIMPLIFIED_GENERATOR %s %s simscape=%.3e limit=%.0e\n", name, column,
                    errors[column], limit(column))
                @test errors[column] <= limit(column)
            end
        end
    end
end

end
