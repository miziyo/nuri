# 작업 312p: Fuel Cell, Electrolyzer (ee_lib/Sources)를 PC Simscape 기록 22개 (docs/problems/312p-pc-probe.md)에 비교한다.
# BDF rtol 1e-10. 판정: 열마다 최대 크기로 나눈 오차 ≤ 1e-5. 계단 시각의 기록 점은 뺀다.
# 전해조 pH는 물 온도 363.15 K 이하 점만 본다 (물 밀도 표 차이, fixture 주석). 동적 pH의 전류는 ρ → 0 근처를 뺀다.
module ElectricalFuelCellElectrolyzerBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "fuel_cell_electrolyzer_fixtures.jl"))
using .ElectricalFuelCellElectrolyzerFixtures

const LIMIT = 1e-5

relative_error(values, record, rows) = maximum(abs, values[rows] .- record[rows]) / max(maximum(abs, record), 1e-300)

@testset "312p Electrical Fuel Cell, Electrolyzer" begin
    for name in sort(collect(keys(FUEL_CELL_CASES)))
        @testset "$name" begin
            record = record_312p(name)
            times_s = record["t_s"]
            rows = compare_rows(name, times_s)
            result = simulate(fuel_cell_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=times_s[end], n_steps=length(times_s) - 1)
            values = result.outputs["net"]
            detailed = size(values, 1) > 2
            columns = detailed ? (("dissipated_W", 1), ("exhaust_m3_per_s", 2), ("water_kg_per_s", 3), ("v_V", 4)) :
                      (("dissipated_W", 1), ("v_V", 2))
            worst = maximum(relative_error(values[row, :], record[column], rows) for (column, row) in columns)
            @printf("ELECTRICAL_FUEL_CELL %s simscape=%.3e\n", name, worst)
            @test worst <= LIMIT
        end
    end
    for name in sort(collect(keys(ELECTROLYZER_CASES)))
        @testset "$name" begin
            record = record_312p(name)
            times_s = record["t_s"]
            result = simulate(electrolyzer_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=times_s[end], n_steps=length(times_s) - 1)
            values = result.outputs["net"]
            rows = current_rows(name, record)
            worst = maximum(relative_error(values[row, :], record[column], rows)
                            for (column, row) in (("i_A", 5), ("H2_kg_per_s", 3), ("H2O_kg_per_s", 4)))
            worst = max(worst, relative_error(values[2, :], record["pH"], ph_rows(name, record)),
                relative_error(values[1, :], record["purge_volume_m3"], compare_rows(name, times_s)))
            @printf("ELECTRICAL_ELECTROLYZER %s simscape=%.3e\n", name, worst)
            @test worst <= LIMIT
        end
    end
end

end
