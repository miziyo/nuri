# 작업 312z: Average-Value Voltage Source Converter (Three-Phase)의 변조파·크기·각 입력과 손실 고정·계수·표 방식을 PC Simscape
# 기록 5사례 (docs/problems/312z-pc-probe.md 1절)에 비교한다. BDF rtol 1e-8. 기록은 가변 간격 (허용 오차 1e-7)이다.
# 오차는 열마다 (최대 차이)/(기록 최대 크기)이고, 상전압은 세 상 평균을 뺀 값이다. 손실은 기록의 V_dc와 전류를 Nuri 손실
# 식에 넣어 비교한다.
# 판정: 상 전류와 I_dc 2e-5, 나머지 1e-6. 상 전류의 6e-6은 변환기 중성점 누설의 차이다 (Simscape 1e-6 S, Nuri 1e-5 S:
# 1e-6이면 회로망 Newton이 수렴하지 않는다, average_value_vsc.jl 설명). 부하 별점의 10 kΩ 접지와 나뉘어 상 전류가 상대
# 1e-5 정도 바뀐다.
# 펄스 막힘 (av_blocked, av_rectifier)은 아직 없다 (보고서 312z 남은 일).
module ElectricalThreePhaseVSC312zBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "three_phase_vsc_312z_fixtures.jl"))
using .ElectricalThreePhaseVSC312zFixtures

limit(column) = startswith(column, "i") ? 2e-5 : 1e-6

@testset "312z Electrical three-phase average-value VSC (input, losses)" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    for name in sort(collect(keys(THREE_VSC_CASES)))
        @testset "$name" begin
            errors = three_vsc_errors(name, solver)[1]
            for column in sort(collect(keys(errors)))
                @printf("ELECTRICAL_THREE_VSC_312Z %s %s simscape=%.3e limit=%.0e\n", name, column, errors[column],
                    limit(column))
                @test errors[column] <= limit(column)
            end
        end
    end
end

end
