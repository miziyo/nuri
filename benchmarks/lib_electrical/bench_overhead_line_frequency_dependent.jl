# 작업 312n: Frequency-Dependent Overhead Line (Three-Phase)을 기준해, 가공선 이론, Simscape 기록 (PC 측정
# docs/problems/312n-pc-probe.md)에 비교한다. 블록은 물리 이론 모델이라 Simscape 근사 식과 같지 않다 (STILL_DIFFERENT).
# 판정:
# - 기준해 (같은 사다리, 행렬 지수): 계단 6사례, 여섯 단자 전류 오차 ≤ 1e-5 (출력마다 최대 크기로 나눔).
# - 가공선 이론 모드 (s = 1000, 3000): ≤ 1e-4. s = 1e4: ≤ 5e-3 (사다리 구간 50개의 분산).
# - Simscape: 모드 (s = 1000, 3000) ≤ 1.5 %, 먼 끝 전류 도착 시각 (최대값의 1 %, 10 %) ≤ 2 %, 60 Hz 부하 사례의
#   마지막 주기 실효값 12개 ≤ 1.5 %.
module ElectricalOverheadLineBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "overhead_line_frequency_dependent_fixtures.jl"))
using .ElectricalOverheadLineFixtures

const COLUMNS = ("i_a1_A", "i_b1_A", "i_c1_A", "i_a2_A", "i_b2_A", "i_c2_A")
const LOAD_COLUMNS = (COLUMNS..., "v_a1_V", "v_b1_V", "v_c1_V", "v_a2_V", "v_b2_V", "v_c2_V")

@testset "312n Electrical Frequency-Dependent Overhead Line" begin
    line = OverheadLineFrequencyDependent()
    @testset "모드" begin
        for (s, theory_limit, simscape_limit) in ((1e3, 1e-4, 0.015), (3e3, 2e-4, 0.015), (1e4, 5e-3, Inf))
            theory = theory_line_modes(s, 150e3)
            ladder = ladder_line_modes(line, s)
            record = record_line_modes(s)
            theory_error = maximum(abs.(ladder .- theory) ./ abs.(theory))
            simscape_error = maximum(abs.(ladder .- record) ./ abs.(record))
            @printf("ELECTRICAL_OVERHEAD_LINE modes s=%.0f theory=%.3e simscape=%.3e\n", s, theory_error,
                simscape_error)
            @test theory_error <= theory_limit
            @test simscape_error <= simscape_limit
        end
    end
    for name in ("step_a", "step_b", "step_c", "step_a_half", "step_b_half", "step_c_half")
        @testset "$name" begin
            record = line_record(name)
            times_s = record["t_s"]
            result = simulate(line_case_system(name), BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10);
                t_end=times_s[end], n_steps=length(times_s) - 1)
            values = result.outputs["net"]
            reference_error = line_relative_error(values, line_reference_outputs(name, times_s))
            far = LINE_CASES[name].driven + 3
            peak = maximum(abs, record[COLUMNS[far]])
            arrival_error = 0.0
            for level in (0.01, 0.1)
                block_s = first_time_s(times_s, values[far, :], level * peak)
                record_s = first_time_s(times_s, record[COLUMNS[far]], level * peak)
                arrival_error = max(arrival_error, abs(block_s - record_s) / record_s)
            end
            @printf("ELECTRICAL_OVERHEAD_LINE %s reference=%.3e arrival=%.3e\n", name, reference_error, arrival_error)
            @test reference_error <= 1e-5
            @test arrival_error <= 0.02
        end
    end
    @testset "load" begin
        record = line_record("load")
        times_s = record["t_s"]
        result = simulate(line_case_system("load"), BDF(; relative_tolerance=1e-6, absolute_tolerance=1e-6);
            t_end=times_s[end], n_steps=length(times_s) - 1)
        values = result.outputs["net"]
        worst = maximum(abs(last_cycle_rms(times_s, values[k, :]) / last_cycle_rms(times_s, record[column]) - 1)
                        for (k, column) in enumerate(LOAD_COLUMNS))
        @printf("ELECTRICAL_OVERHEAD_LINE load rms=%.3e\n", worst)
        @test worst <= 0.015
    end
end

end
