# B1: 줄인 ODE 기준해와 비교한다. B2: Simscape R2026a ode15s 기록과 비교한다.
# B3: 표 경계를 지날 때 발생하는 맞물림별 사건 수를 검사한다.
# 기준 파일과 판정 한계는 planetary_fixtures.jl과 작업 050 명세에 있다.
module PlanetaryBenchmark

using Printf
using Test
using NuriODE: DormandPrince, BDF, NDF

include("planetary_fixtures.jl")
using .PlanetaryFixtures

@testset "050. 유성 기어" begin
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    tolerances = (1e-6, 1e-8, 1e-10)
    for name in PLANETARY_MODELS
        reference = planetary_reference(name)
        simscape = planetary_simscape(name)
        model = Symbol(name)
        for (method_index, (label, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate(tolerances)
                @testset "$name $label rtol=$rtol" begin
                    method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                    actual, result = planetary_records(name, method)
                    reference_error = planetary_relative_error(reference, actual)
                    simscape_error = planetary_relative_error(simscape, actual)
                    events = length(result.events)
                    @printf("PLANETARY %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
                        name, label, rtol, reference_error, simscape_error, events)
                    @test reference_error <= PLANETARY_REFERENCE_LIMITS[model][method_index][tolerance_index]
                    if rtol == 1e-10
                        @test simscape_error <= PLANETARY_SIMSCAPE_LIMITS[model]
                        @test events == PLANETARY_EVENT_COUNTS[model]
                    end
                end
            end
        end
    end
end

end
