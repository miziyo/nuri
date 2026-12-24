# 작업 312l: DC Cable을 기준해, 동축 이론, Simscape 기록에 비교한다.
#
# 1. 기준해 (같은 사다리 모델, 블록과 따로 세운 식, 행렬 지수): C1 (100 km), C2 (50 km), BDF rtol 1e-10. 한계 1e-6.
#    0.1 ms 계단 시각의 기록 점은 뺀다 (회로망 출력은 사건 앞 값을 낸다).
# 2. 동축 이론 (Ametani 관 공식 + Saad 땅): 블록 사다리의 Y₂₁ Y₁₁⁻¹ 고유값 (전파 모드)이 이론과 맞는지.
#    주 모드 한계: s = 1000 1/s에서 0.2 %, 3000에서 0.6 %, 10000에서 1.5 % (100구간 집중 정수 오차).
# 3. Simscape (PC 측정 docs/problems/312k-pc-probe.md 4절):
#    - 맞는 것: 주 전파 모드 (이론 대 기록 1 % 안, 블록 사다리 대 기록 s ≤ 3000에서 1 % 안), 먼 끝 도착 시각
#      (부하 전류가 최종값의 10 %, 50 %에 닿는 시각 2 % 안).
#    - 맞지 않는 것: 심선 전류 크기. Simscape 단자 어드미턴스가 비대칭·비수동적이고 심선 어드미턴스가 이론의 약 1.36배다.
#      그래서 기록과의 1e-5 비교는 하지 않는다 (benchmarks/compare/comparison_coverage.jl STILL_DIFFERENT). 값만 출력한다.
module ElectricalDCCableBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "dc_cable_fixtures.jl"))
using .ElectricalDCCableFixtures

const REFERENCE_LIMIT = 1e-6
const MODE_LIMITS = Dict(1000.0 => 2e-3, 3000.0 => 6e-3, 1e4 => 1.5e-2)
const SIMSCAPE_MODE_LIMIT = 1e-2
const ARRIVAL_LIMIT = 2e-2

@testset "312l Electrical DC Cable" begin
    times_s = collect(range(0.0, 10e-3; length=5001))
    keep = setdiff(eachindex(times_s), 51)
    cable = DCCable()
    @testset "전파 모드 (이론, 블록 사다리, Simscape)" begin
        for s in (1000.0, 3000.0, 1e4)
            theory = theory_modes(s, 100e3)
            ladder = ladder_modes(cable, s)
            record = record_modes(s)
            ladder_error = abs(ladder[1] - theory[1]) / abs(theory[1])
            theory_record = abs(theory[1] - record[1]) / abs(record[1])
            ladder_record = abs(ladder[1] - record[1]) / abs(record[1])
            @printf("ELECTRICAL_DC_CABLE mode s=%.0f theory=%.6f ladder=%.6f simscape=%.6f ladder-theory=%.2e theory-simscape=%.2e ladder-simscape=%.2e\n",
                s, theory[1], ladder[1], record[1], ladder_error, theory_record, ladder_record)
            @test ladder_error <= MODE_LIMITS[s]
            @test theory_record <= SIMSCAPE_MODE_LIMIT
            if s <= 3000
                @test ladder_record <= SIMSCAPE_MODE_LIMIT
            end
        end
    end
    for name in ("C1", "C2")
        @testset "$name" begin
            result = simulate(cable_case_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-10);
                t_end=10e-3, n_steps=5000)
            values = result.outputs["net"]
            reference = cable_reference_outputs(name, times_s)
            reference_error = cable_relative_error(values[:, keep], reference[:, keep])
            record = cable_record(CABLE_CASES[name].record)
            # 기록의 i2_c는 케이블 끝으로 들어가는 전류 = −부하 전류.
            final_A = abs(record["i2_c_A"][end])
            arrivals = [(arrival_time_s(times_s, values[2, :], level * final_A),
                arrival_time_s(record["t_s"], record["i2_c_A"], level * final_A)) for level in (0.1, 0.5)]
            # 원천 쪽 첫 전류 (계단 뒤 10 µs).
            sending = (values[1, 56], record["i1_c_A"][56])
            @printf("ELECTRICAL_DC_CABLE %s reference=%.3e arrival10=%.4e/%.4e arrival50=%.4e/%.4e sending=%.3f/%.3f\n",
                name, reference_error, arrivals[1][1], arrivals[1][2], arrivals[2][1], arrivals[2][2], sending[1],
                sending[2])
            @test reference_error <= REFERENCE_LIMIT
            for (model_s, simscape_s) in arrivals
                @test abs(model_s - simscape_s) / (simscape_s - 1e-4) <= ARRIVAL_LIMIT
            end
        end
    end
end

end
