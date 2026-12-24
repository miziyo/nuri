# 작업 312u: RC Servo를 PC Simscape 기록 18사례 (docs/problems/312t-pc-probe.md 5절)에 비교한다. BDF rtol 1e-8.
# 판정: 각 ≤ 1e-3도, 요구 각 ≤ 1e-6도, 펄스 폭 ≤ 1e-9 ms, 전원 전류 ≤ 1e-4 A.
# 예외: 떨리는 사례 (rc_load, rc_inertia, rc_push)의 전원 전류는 켜짐·꺼짐이 빨리 바뀌어 한 점이 크게 다르다 (PC 측정
# 6절과 같은 판단). 이 사례는 각으로만 판정하고 전류 차이는 값만 적는다.
module ElectricalServoBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "servo_fixtures.jl"))
using .ElectricalServoFixtures

const LIMITS = Dict("angle_deg" => 1e-3, "demand_deg" => 1e-6, "pulse_width_ms" => 1e-9, "supply_A" => 1e-4)
const CHATTERING = ("rc_load", "rc_inertia", "rc_push")

@testset "312u Electrical RC Servo" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    for name in sort(collect(keys(SERVO_CASES)))
        @testset "$name" begin
            errors = servo_errors(name, solver)[1]
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_RC_SERVO %s %s simscape=%.3e\n", name, column, errors[column])
                if column == "supply_A" && name in CHATTERING
                    continue
                end
                @test errors[column] <= LIMITS[column]
            end
        end
    end
end

end
