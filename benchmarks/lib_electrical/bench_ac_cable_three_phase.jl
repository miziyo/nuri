# 작업 312m: AC Cable (Three-Phase)을 기준해와 Simscape 기록 (PC 측정 docs/problems/312m-pc-probe.md)에 비교한다.
# 사례 11개 (계단 8, 부하 3), BDF rtol 1e-10. 판정: 상·시스 전류 12개, 출력마다 최대 크기로 나눈 오차 ≤ 1e-5.
# g 단자 전류는 비교하지 않는다 (Simscape 값이 키르히호프 전류 법칙에 맞지 않음, g를 접지하면 상·시스 전류에 영향 없음).
module ElectricalACCableBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "ac_cable_three_phase_fixtures.jl"))
using .ElectricalACCableFixtures

const LIMIT = 1e-5

@testset "312m Electrical AC Cable (Three-Phase)" begin
    for name in sort(collect(keys(AC_CABLE_CASES)))
        @testset "$name" begin
            times_s, record = ac_cable_record_outputs(name)
            t_end = times_s[end]
            result = simulate(ac_cable_case_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=t_end, n_steps=length(times_s) - 1)
            values = result.outputs["net"]
            reference = ac_cable_reference_outputs(name, times_s)
            reference_error = ac_cable_error(name, times_s, values, reference)
            simscape_error = ac_cable_error(name, times_s, values, record)
            @printf("ELECTRICAL_AC_CABLE %s reference=%.3e simscape=%.3e\n", name, reference_error, simscape_error)
            @test reference_error <= LIMIT
            @test simscape_error <= LIMIT
        end
    end
end

end
