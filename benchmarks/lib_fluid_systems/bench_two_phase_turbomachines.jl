# 작업 510 510c 2상 터보 기계 시험 모델 K1 (압축기), K2 (용적형 압축기), K3 (터빈)을 기준해 (BDF rtol 1e-12)와 (있으면) Simscape 기록으로 검증한다.
module TwoPhaseTurbomachinesBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("two_phase_turbomachines_fixtures.jl")
using .TwoPhaseTurbomachinesFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "510c. 2상 터보 기계 K1–K3" begin
    for name in TWO_PHASE_TURBOMACHINES_MODELS
        system = build_two_phase_turbomachines_system(name)
        reference = two_phase_turbomachines_reference(name)
        simscape = two_phase_turbomachines_simscape(name)
        if isnothing(simscape)
            println("TWO_PHASE_TURBOMACHINES $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(TWO_PHASE_TURBOMACHINES_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            if isnothing(limits[method_index])
                continue
            end
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=TWO_PHASE_TURBOMACHINES_END_S, n_steps=TWO_PHASE_TURBOMACHINES_STEPS)
                outputs = result.outputs["net"]
                reference_error = two_phase_turbomachines_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = two_phase_turbomachines_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= getproperty(TWO_PHASE_TURBOMACHINES_SIMSCAPE_LIMITS, Symbol(name))
                end
                @printf("TWO_PHASE_TURBOMACHINES %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
