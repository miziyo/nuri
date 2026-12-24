# 작업 312z: Average-Value Voltage Source Converter (단상)를 PC Simscape 기록 3사례 (docs/problems/312z-pc-probe.md 1절)에
# 비교한다. BDF rtol 1e-8. 오차는 열마다 (최대 차이)/(기록 최대 크기)다.
# 판정 한계는 기록 자체의 수치 오차에서 정했다.
# - av_single, av_single_step: Simscape 로컬 풀이기 (후진 오일러 10 µs) 기록이다. PC가 간격을 20 µs로 늘려 다시 풀었더니
#   파형이 1.7 %, 1.8 % 바뀌었다 (측정 문서 9절). 1차 방법이라 10 µs 기록의 오차도 같은 크기다. 한계 2e-2.
# - av_single_angle: 가변 간격 기록 (허용 오차 1e-6). 한계 2e-5.
module ElectricalSinglePhaseVSCBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "single_phase_vsc_fixtures.jl"))
using .ElectricalSinglePhaseVSCFixtures

const LIMITS = Dict("av_single" => 2e-2, "av_single_step" => 2e-2, "av_single_angle" => 2e-5)

@testset "312z Electrical single-phase average-value VSC" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    for name in sort(collect(keys(SINGLE_VSC_CASES)))
        @testset "$name" begin
            errors = single_vsc_errors(name, solver)[1]
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_SINGLE_VSC %s %s simscape=%.3e limit=%.0e\n", name, column, errors[column],
                    LIMITS[name])
                @test errors[column] <= LIMITS[name]
            end
        end
    end
end

end
