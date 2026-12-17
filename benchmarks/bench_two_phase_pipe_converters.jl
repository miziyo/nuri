# 2상 유체 관과 기계 변환기 (TP6, TP7)를 독립 기준해와 Simscape 기록으로 검증한다.
module TwoPhasePipeConvertersBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("two_phase_basic_fixtures.jl")
using .TwoPhaseBasicFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "059h. 2상 유체 관과 변환기 $name" for name in ("TP6", "TP7")
    system = build_two_phase_basic_system(name)
    # 독립 기준해는 two_phase_basic_reference.m의 ode89 해 (RelTol 1e-13), Simscape 기록은 ode15s (RelTol 1e-10, AbsTol 1e-13)다.
    reference = two_phase_basic_record(name; simscape=false)
    simscape = two_phase_basic_record(name)
    limits = getproperty(TWO_PHASE_PIPE_REFERENCE_LIMITS, Symbol(name))
    simscape_limit = getproperty(TWO_PHASE_PIPE_SIMSCAPE_LIMITS, Symbol(name))
    t_end = getproperty(TWO_PHASE_BASIC_END_S, Symbol(name))
    for (method_index, (label, method_type)) in enumerate(METHODS)
        for (tolerance_index, rtol) in enumerate(TOLERANCES)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(system, method; t_end, n_steps=TWO_PHASE_BASIC_STEPS)
            outputs = result.outputs["net"]
            reference_error = two_phase_basic_relative_error(outputs, reference.outputs)
            simscape_field = "-"
            if rtol == 1e-10
                simscape_error = two_phase_basic_relative_error(outputs, simscape.outputs)
                simscape_field = @sprintf("%.9e", simscape_error)
                @test simscape_error <= simscape_limit
            end
            @printf("TWO_PHASE_PIPE %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                name, label, rtol, reference_error, simscape_field)
            @test reference_error <= limits[method_index][tolerance_index]
        end
    end
end

end
