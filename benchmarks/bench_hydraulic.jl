# 유압 모델을 독립 기준해와 Simscape 기록으로 검증한다.
module HydraulicBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("hydraulic_fixtures.jl")
using .HydraulicFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "058d, 058f. 유압 H1~H5" begin
    for name in HYDRAULIC_MODELS
        system = build_hydraulic_system(name)
        # B1은 손으로 푼 유압 상태 방정식의 ode89 독립 기준해 (hydraulic_reference.m, RelTol 1e-13), B2는 Simscape ode15s 기록 (rtol 1e-10, atol 1e-13).
        reference = hydraulic_reference(name)
        simscape = hydraulic_reference(name; simscape=true)
        reference_limits = getproperty(HYDRAULIC_REFERENCE_LIMITS, Symbol(name))
        simscape_limit = getproperty(HYDRAULIC_SIMSCAPE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=HYDRAULIC_END_S, n_steps=HYDRAULIC_STEPS)
                outputs = result.outputs["net"]
                reference_error = hydraulic_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10
                    simscape_error = hydraulic_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= simscape_limit
                end
                @printf("HYDRAULIC %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= reference_limits[method_index][tolerance_index]
            end
        end
    end
end

end
