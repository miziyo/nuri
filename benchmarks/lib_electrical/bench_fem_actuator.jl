# 작업 313d: FEM-Parameterized Linear·Rotary Actuator를 PC Simscape 기록 8사례 (docs/problems/313c-pc-probe.md 2절)에
# 비교한다. BDF rtol 1e-12, atol 1e-14. 모든 기록 점을 비교한다 (fa_l_free의 단자 전압만 계단 시각 한 점을 뺀다).
# 판정: 단자 전압 ≤ 1e-7 V, 권선 전류 ≤ 1e-9 A, 위치 ≤ 5e-8 mm (deg), 속도 ≤ 1e-9, 자기력 (토크) ≤ 1e-7,
# 자속 ≤ 1e-9 Wb. 위치는 기록 쪽 적분 오차 (1e-8 mm 크기)가 있고, 힘과 smooth 전압은 그 위치 차이를 표 기울기로 옮긴
# 만큼 다르다 (측정 문서 9절의 makima 비교도 8.4e-8 N). 축이 자유인 fa_l_free (Simscape 허용 오차 1e-8)는 전류,
# 위치, 속도, 힘 모두 ≤ 1e-7이다 (기록 크기 0.86 A, 1.5 mm, 0.36 m/s, 7.1 N).
module ElectricalFEMActuatorBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "fem_actuator_fixtures.jl"))
using .ElectricalFEMActuatorFixtures

function limit(name, column)
    if name == "fa_l_free"
        return 1e-7
    elseif column == "v_V" || startswith(column, "magnetic")
        return 1e-7
    elseif startswith(column, "position")
        return 5e-8
    end
    return 1e-9
end

@testset "313d Electrical FEM Actuator" begin
    solver = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    for name in sort(collect(keys(FEM_ACTUATOR_CASES)))
        @testset "$name" begin
            errors = fem_actuator_errors(name, solver)[1]
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_FEM_ACTUATOR %s %s simscape=%.3e\n", name, column, errors[column])
                @test errors[column] <= limit(name, column)
            end
        end
    end
end

end
