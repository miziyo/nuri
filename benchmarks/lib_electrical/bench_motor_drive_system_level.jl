# 작업 313d: Motor & Drive (System Level)를 PC Simscape 기록 10사례 (docs/problems/313c-pc-probe.md 6절)에 비교한다.
# BDF rtol 1e-12, atol 1e-14. 판정에서 빼는 점은 fixtures의 `motor_drive_skipped`에 있다 (한계 기록의 갱신 안 된 점,
# md_switch의 스위치 시각 한 점, 손실 표 아래쪽 속도 끝의 거울 접기 영역).
# 판정: 지연한 지령·전기 토크·포트 토크 ≤ 1e-7 N·m, 한계 ≤ 1e-9 N·m, 전류 ≤ 5e-7 A, 소산 전력 ≤ 5e-6 W,
# 속도 ≤ 1e-9 rad/s (축이 자유인 md_free는 ≤ 1e-6 rad/s, 기록 크기 100 rad/s).
# 지연 지령의 차이 (가장 큰 것은 md_overtorque 4.6e-8 N·m, 기록 크기 0.2 N·m)는 기록 쪽 적분 오차다: 정현파 지령의 지연
# (T_c = 1 ms)은 해석해와 Nuri가 맞고, 기록은 주기마다 같은 1.2e-8 N·m 차이를 보인다. 전류와 소산 전력의 차이는 그 차이를
# 손실 식 (k T², k = 1220 W/(N·m)²)으로 옮긴 크기다.
module ElectricalMotorDriveBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "motor_drive_fixtures.jl"))
using .ElectricalMotorDriveFixtures

function limit(name, column)
    if column == "speed_rad_per_s"
        return name == "md_free" ? 1e-6 : 1e-9
    elseif column == "limit_Nm"
        return 1e-9
    elseif column == "i_A"
        return 5e-7
    elseif column == "loss_W"
        return 5e-6
    end
    return 1e-7
end

@testset "313d Electrical Motor & Drive (System Level)" begin
    solver = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    for name in sort(collect(keys(MOTOR_DRIVE_CASES)))
        @testset "$name" begin
            errors = motor_drive_errors(name, solver)[1]
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_MOTOR_DRIVE %s %s simscape=%.3e\n", name, column, errors[column])
                @test errors[column] <= limit(name, column)
            end
        end
    end
end

end
