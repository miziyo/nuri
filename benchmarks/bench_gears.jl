# 작업 051 B1~B3. 줄인 ODE 기준해, Simscape R2026a ode15s 기록, 효율표 사건을 검사한다.
using Test, Printf
using NuriODE: DormandPrince, BDF, NDF

include("gear_fixtures.jl")
using .GearFixtures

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
                    method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                    records, result = gear_records(name, method)
                    reference_error = gear_relative_error(reference, records)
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
