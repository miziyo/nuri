# 056a의 기준해와 Simscape 출력에 대한 정확도를 검사한다.
module LookupTableBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("lookup_table_fixtures.jl")
using .LookupTableFixtures: LOOKUP_MODELS, LOOKUP_STOP_S, LOOKUP_STEPS,
    LOOKUP_REFERENCE_LIMITS, LOOKUP_SIMSCAPE_LIMITS, lookup_fixture, build_lookup_system,
    lookup_reference, lookup_output_matrix, lookup_relative_error

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "056a. 격자 조회 표 T1~T6" begin
    for name in LOOKUP_MODELS
        system = build_lookup_system(lookup_fixture(name))
        reference = lookup_reference(name)
        simscape = lookup_reference(name; simscape=true)
        reference_limits = getproperty(LOOKUP_REFERENCE_LIMITS, Symbol(name))
        simscape_limit = getproperty(LOOKUP_SIMSCAPE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=LOOKUP_STOP_S, n_steps=LOOKUP_STEPS)
                outputs = lookup_output_matrix(result)
                reference_error = lookup_relative_error(outputs, reference.outputs)

                simscape_field = "-"
                if rtol == 1e-10
                    simscape_error = lookup_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= simscape_limit
                end
                @printf("LOOKUP_TABLE %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= reference_limits[method_index][tolerance_index]
            end
        end
    end
end

end
