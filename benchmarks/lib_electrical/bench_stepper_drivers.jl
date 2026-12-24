# 작업 312r: Stepper Motor Driver, Unipolar Stepper Motor Driver를 PC Simscape 기록 13개 (docs/problems/312r-pc-probe.md 2·3절)에
# 비교한다. BDF rtol 1e-9. 판정: 열마다 최대 크기 (0인 열은 1e-6)로 나눈 오차 ≤ 1e-6.
# 걸음 순간 (ENA·REV 기록이 앞뒤 점과 다른 점)은 뺀다 (fixture 주석, PC 검산과 같은 규칙).
module ElectricalStepperDriverBenchmark

using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf
using Test

include(joinpath(@__DIR__, "stepper_driver_fixtures.jl"))
using .ElectricalStepperDriverFixtures

@testset "312r Electrical stepper motor drivers" begin
    for name in sort(collect(keys(DRIVER_CASES)))
        @testset "$name" begin
            record = record_driver(name)
            times_s = record["t_s"]
            rows = driver_compare_rows(name, record)
            result = simulate(driver_system(name), BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-12);
                t_end=times_s[end], n_steps=length(times_s) - 1)
            values = result.outputs["net"]
            worst = maximum(maximum(abs, sign * values[row, rows] .- record[column][rows]) /
                            max(maximum(abs, record[column]), 1e-6) for (column, row, sign) in driver_columns(name))
            @printf("ELECTRICAL_STEPPER_DRIVER %s simscape=%.3e\n", name, worst)
            @test worst <= 1e-6
        end
    end
end

end
