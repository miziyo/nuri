# 작업 312q: DC-DC Converter (`RegulatedDCDCConverter`)를 PC Simscape 기록 22개 (docs/problems/312q-pc-probe.md 1절)에 비교한다.
# BDF rtol 1e-10. 판정: 열마다 최대 크기로 나눈 오차 ≤ 1e-5. 뺀 점은 fixture의 dcdc_compare_rows 주석에 있다
# (계단 시각, 입력 전류로 전환하는 Simscape 구간).
module ElectricalRegulatedDCDCBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "regulated_dc_dc_fixtures.jl"))
using .ElectricalRegulatedDCDCFixtures

relative_error(values, record, rows) = maximum(abs, values[rows] .- record[rows]) / max(maximum(abs, record), 1e-300)

@testset "312q Electrical DC-DC Converter" begin
    for name in sort(collect(keys(DCDC_CASES)))
        @testset "$name" begin
            record = record_312q(name)
            times_s = record["t_s"]
            rows = dcdc_compare_rows(name, record)
            result = simulate(dcdc_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=times_s[end], n_steps=length(times_s) - 1)
            values = result.outputs["net"]
            columns = [("loss_W", 1), ("v1_V", 2), ("i1_A", 3), ("v2_V", 4), ("i2_A", 5)]
            if haskey(record, "T_K")
                push!(columns, ("T_K", 6))
            end
            worst = maximum(relative_error(values[row, :], record[column], rows) for (column, row) in columns)
            @printf("ELECTRICAL_DC_DC %s simscape=%.3e\n", name, worst)
            @test worst <= 1e-5
        end
    end
end

end
