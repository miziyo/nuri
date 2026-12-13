# 작업 051b B1~B3. 독립 ODE 기준해, Simscape R2026a ode15s 기록과 사건 수를 검사한다.
using Test, Printf
using NuriODE: DormandPrince, BDF, NDF

include("gear_backlash_fixtures.jl")
using .GearBacklashFixtures

@testset "Simple Gear 백래시" begin
    for name in GEAR_BACKLASH_MODELS
        @testset "$name" begin
            reference = gear_backlash_reference(name)
            simscape = gear_backlash_simscape(name)
            limits = getproperty(GEAR_BACKLASH_REFERENCE_LIMITS, Symbol(name))
            simscape_limit = getproperty(GEAR_BACKLASH_SIMSCAPE_LIMITS, Symbol(name))
            event_count = getproperty(GEAR_BACKLASH_EVENT_COUNTS, Symbol(name))
            methods = (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))
            for (i, (label, method_type)) in enumerate(methods)
                for (n, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                    method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                    records, result = gear_backlash_records(name, method)
                    reference_error = GearBacklashFixtures.gear_relative_error(reference, records)
                    simscape_difference = GearBacklashFixtures.gear_relative_error(simscape, records)
                    events = length(result.events)
                    @printf("GEARS_BACKLASH %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
                        name, label, rtol, reference_error, simscape_difference, events)
                    @test reference_error <= limits[i][n]
                    if rtol == 1e-10
                        if simscape_limit !== nothing
                            @test simscape_difference <= simscape_limit
                        end
                        @test events == event_count
                    end
                end
            end
        end
    end
end
