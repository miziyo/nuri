# 작업 312r: Dynamic Load (직류, 단상)와 Dynamic Load (Three-Phase)를 PC Simscape 기록 14개 (docs/problems/312r-pc-probe.md
# 4절)에 비교한다. BDF rtol 1e-8. 판정: 열마다 최대 크기로 나눈 오차가 직류 ≤ 1e-9, 3상 ≤ 1e-6, 단상 ≤ 1e-4.
# 단상 한계가 큰 까닭: Simscape 단상 기록은 RelTol 1e-6으로 쟀고 허용 오차를 10배로 하면 기록이 9.1e-5 바뀐다 (PC 측정).
# 원천 전압과 P, Q가 뛰는 순간의 기록 점은 뺀다 (fixture 주석).
module ElectricalDynamicLoadBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "dynamic_load_fixtures.jl"))
using .ElectricalDynamicLoadFixtures

const LIMITS = Dict(:dc => 1e-9, :ac => 1e-4, :three => 1e-6)

@testset "312r Electrical Dynamic Load" begin
    for name in sort(collect(keys(LOAD_CASES)))
        @testset "$name" begin
            record = record_load(name)
            times_s = record["t_s"]
            rows = load_compare_rows(name, record)
            result = simulate(load_system(name), BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8);
                t_end=times_s[end], n_steps=length(times_s) - 1)
            values = result.outputs["net"]
            worst = maximum(maximum(abs, values[row, rows] .- record[column][rows]) / maximum(abs, record[column])
                            for (column, row) in load_columns(name))
            @printf("ELECTRICAL_DYNAMIC_LOAD %s simscape=%.3e\n", name, worst)
            @test worst <= LIMITS[LOAD_CASES[name][1]]
        end
    end
end

end
