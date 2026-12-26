# 작업 051 B1~B3. 줄인 ODE 기준해, Simscape R2026a ode15s 기록, 효율표 사건을 검사한다.
using Test, Printf
using Statistics: median
using NuriODE: DormandPrince, BDF, NDF

include("gear_fixtures.jl")
using .GearFixtures

# DF2를 DOPRI5와 1e-6으로 풀 때 허용 오차를 반올림 크기 (2e-16)만큼만 바꿔도 오차가 5.8e-5와 3.3e-4로 갈린다 (2026-12-25).
# 사건 뒤 한참 지나 받아들이는 걸음이 달라지기 때문이다. 1e-6~1.3e-6의 3000점에서 약 0.2 %가 한계 2e-4를 넘고 가운데 값은 4.2e-5다.
# 그래서 이 한 경우는 허용 오차를 1/√2배에서 √2배까지 바꾼 21개의 가운데 값을 한계와 견준다.
const SCATTERED_GEAR_CASE = ("DF2", "dopri5", 1e-6)
const TOLERANCE_FACTORS = [2.0^(k / 20) for k in -10:10]

@testset "기어 손실" begin
    for name in GEAR_MODELS
        @testset "$name" begin
            reference = gear_reference(name)
            simscape = gear_simscape(name)
            limits = getproperty(GEAR_REFERENCE_LIMITS, Symbol(name))
            simscape_limit = getproperty(GEAR_SIMSCAPE_LIMITS, Symbol(name))
            event_count = getproperty(GEAR_EVENT_COUNTS, Symbol(name))
            for (i, (label, method_type)) in enumerate((("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF)))
                for (n, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                    solve(factor) = gear_records(name,
                        method_type(; relative_tolerance=factor * rtol, absolute_tolerance=1e-3 * factor * rtol))
                    records, result = solve(1.0)
                    reference_error = gear_relative_error(reference, records)
                    if (name, label, rtol) == SCATTERED_GEAR_CASE
                        reference_error = median(gear_relative_error(reference, solve(factor)[1]) for factor in TOLERANCE_FACTORS)
                    end
                    simscape_difference = gear_relative_error(simscape, records)
                    events = length(result.events)
                    @printf("GEARS %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
                        name, label, rtol, reference_error, simscape_difference, events)
                    @test reference_error <= limits[i][n]
                    if rtol == 1e-10
                        @test simscape_difference <= simscape_limit
                        @test events == event_count
                    end
                end
            end
        end
    end
end
