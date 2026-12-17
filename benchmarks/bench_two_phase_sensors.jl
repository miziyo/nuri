# 2상 유체 물성 센서 (TP3)를 독립 기준해와 Simscape 기록으로 검증한다.
module TwoPhaseSensorsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("two_phase_basic_fixtures.jl")
using .TwoPhaseBasicFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "059g2. 2상 유체 물성 센서 TP3" begin
    system = build_two_phase_basic_system("TP3")
    # 독립 기준해는 two_phase_basic_reference.m의 TP2 해 (ode89, RelTol 1e-13)와 그 절점 값에서 따로 계산한 센서 값,
    # Simscape 기록은 ode15s (RelTol 1e-10, AbsTol 1e-13)다.
    reference = two_phase_basic_record("TP3"; simscape=false)
    simscape = two_phase_basic_record("TP3")
    for (method_index, (label, method_type)) in enumerate(METHODS)
        for (tolerance_index, rtol) in enumerate(TOLERANCES)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(system, method; t_end=TWO_PHASE_BASIC_END_S.TP3, n_steps=TWO_PHASE_BASIC_STEPS)
            outputs = result.outputs["net"]
            reference_error = two_phase_basic_relative_error(outputs, reference.outputs)
            simscape_field = "-"
            if rtol == 1e-10
                simscape_error = two_phase_basic_relative_error(outputs, simscape.outputs)
                simscape_field = @sprintf("%.9e", simscape_error)
                @test simscape_error <= TWO_PHASE_SENSORS_SIMSCAPE_LIMIT
            end
            @printf("TWO_PHASE_SENSORS TP3 %s rtol=%.0e reference=%.9e simscape=%s\n",
                label, rtol, reference_error, simscape_field)
            @test reference_error <= TWO_PHASE_SENSORS_REFERENCE_LIMITS[method_index][tolerance_index]
        end
    end
end

end
