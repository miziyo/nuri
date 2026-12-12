# 작업 051a B1~B3. 독립 ODE 기준해, Simscape R2026a ode15s 기록과 사건 수를 검사한다.
using Test, Printf
using NuriODE: DormandPrince, BDF, NDF

include("gear_load_fixtures.jl")
using .GearLoadFixtures

@testset "부하 의존 및 가변 효율 기어" begin
    for name in GEAR_LOAD_MODELS
        @testset "$name" begin
            reference = gear_load_reference(name)
            simscape = gear_load_simscape(name)
            limits = getproperty(GEAR_LOAD_REFERENCE_LIMITS, Symbol(name))
            simscape_limit = getproperty(GEAR_LOAD_SIMSCAPE_LIMITS, Symbol(name))
            event_count = getproperty(GEAR_LOAD_EVENT_COUNTS, Symbol(name))
            methods = (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))
            for (i, (label, method_type)) in enumerate(methods)
                for (n, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                    method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                    records, result = gear_load_records(name, method)
                    reference_error = GearLoadFixtures.gear_relative_error(reference, records)
                    simscape_difference = GearLoadFixtures.gear_relative_error(simscape, records)
                    events = length(result.events)
                    @printf("GEARS_LOAD %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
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
