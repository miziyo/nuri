# 작업 313b: Rotating Air Gap, Magnetic Rotor를 PC Simscape 기록 5사례 (docs/problems/312z-pc-probe.md 6~7절)에
# 비교한다. BDF rtol 1e-9. 축은 2π rad/s로 돌고 기록은 1 ms (Magnetic Rotor 2 ms) 간격이다.
# 판정: 자속 ≤ 1e-14 Wb (기록 9e-4 Wb의 열두 자리), 토크 ≤ 1e-10 N·m (기록 2.1 N·m), 각 ≤ 1e-9도, 기자력 ≤ 1e-9 A.
# Magnetic Rotor의 치 기자력은 자기 저항과의 분압으로 정해지므로 기록 32 A에 대해 1e-9 A로 본다.
module ElectricalAirGapBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "air_gap_fixtures.jl"))
using .ElectricalAirGapFixtures

function column_limit(column)
    if startswith(column, "flux")
        return 1e-14
    elseif startswith(column, "torque")
        return 1e-10
    elseif startswith(column, "angle")
        return 1e-9
    end
    return 1e-9
end

@testset "313b Electrical Rotating Air Gap, Magnetic Rotor" begin
    solver = BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-11)
    for name in sort(collect(keys(AIR_GAP_CASES)))
        @testset "$name" begin
            errors = air_gap_errors(name, solver)[1]
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_AIR_GAP %s %s simscape=%.3e\n", name, column, errors[column])
                @test errors[column] <= column_limit(column)
            end
        end
    end
end

end
