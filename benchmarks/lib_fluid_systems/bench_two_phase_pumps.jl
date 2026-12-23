# 작업 510 2상 유체 펌프 시험 모델 Q1 (고정 용량), Q2 (가변 용량), Q3 (원심)를 기준해 (BDF rtol 1e-12)와 (있으면) Simscape 기록으로 검증한다.
module TwoPhasePumpsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("two_phase_pumps_fixtures.jl")
using .TwoPhasePumpsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록과 비교하는 한계 (rtol 1e-10). 기록이 생기면 측정값의 4배로 정한다. 그 전에는 비교하지 않는다.
const TWO_PHASE_PUMPS_SIMSCAPE_LIMIT = 1e-6

@testset "510. 2상 유체 펌프 Q1–Q3" begin
    for name in TWO_PHASE_PUMPS_MODELS
        system = build_two_phase_pumps_system(name)
        reference = two_phase_pumps_reference(name)
        simscape = two_phase_pumps_simscape(name)
        if isnothing(simscape)
            println("TWO_PHASE_PUMPS $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(TWO_PHASE_PUMPS_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            if isnothing(limits[method_index])
                continue
            end
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=TWO_PHASE_PUMPS_END_S, n_steps=TWO_PHASE_PUMPS_STEPS)
                outputs = result.outputs["net"]
                reference_error = two_phase_pumps_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = two_phase_pumps_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= TWO_PHASE_PUMPS_SIMSCAPE_LIMIT
                end
                @printf("TWO_PHASE_PUMPS %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
