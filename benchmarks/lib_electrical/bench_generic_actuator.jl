# 작업 313a: Generic Rotary·Linear Actuator를 PC Simscape 기록 7사례 (docs/problems/312z-pc-probe.md 4절)에 비교한다.
# BDF rtol 1e-12, atol 1e-14. 판정: 전류 ≤ 1e-9 A, 포트 토크 (힘) ≤ 1e-9, 속도를 정한 사례의 속도 ≤ 1e-9.
# 축이 자유인 ga_r_free의 속도는 ≤ 2e-8 rad/s다 (기록 크기 233 rad/s; Simscape 쪽 적분 오차가 측정 문서 9절에서
# 5.7e-9 rad/s다). 모든 기록 점을 비교한다 (ga_r_voltage_pwm의 PWM 문턱과 V = 0 근처 점 포함).
module ElectricalGenericActuatorBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "generic_actuator_fixtures.jl"))
using .ElectricalGenericActuatorFixtures

limit(name, column) = (name == "ga_r_free" && startswith(column, "speed")) ? 2e-8 : 1e-9

@testset "313a Electrical Generic Actuator" begin
    solver = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    for name in sort(collect(keys(GENERIC_ACTUATOR_CASES)))
        @testset "$name" begin
            errors = generic_actuator_errors(name, solver)[1]
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_GENERIC_ACTUATOR %s %s simscape=%.3e\n", name, column, errors[column])
                @test errors[column] <= limit(name, column)
            end
        end
    end
end

end
