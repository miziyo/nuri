# 작업 504b 축압기·탱크 (TL) 시험 모델 C1을 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module TLAccumulatorsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("tl_accumulators_fixtures.jl")
using .TLAccumulatorsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록 (PC R2026a, ode15s rtol 1e-10)과 비교하는 한계 (rtol 1e-10).
# 측정 최대 5.1e-8 (BDF, 탱크 온도)의 4배를 올림했다.
const TL_ACCUMULATORS_SIMSCAPE_LIMIT = 3e-7

@testset "504b. 축압기·탱크 (TL) C1" begin
    for name in TL_ACCUMULATORS_MODELS
        system = build_tl_accumulators_system(name)
        reference = tl_accumulators_reference(name)
        simscape = tl_accumulators_simscape(name)
        if isnothing(simscape)
            println("TL_ACCUMULATORS $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(TL_ACCUMULATORS_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=TL_ACCUMULATORS_END_S, n_steps=TL_ACCUMULATORS_STEPS)
                outputs = result.outputs["net"]
                reference_error = tl_accumulators_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = tl_accumulators_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= TL_ACCUMULATORS_SIMSCAPE_LIMIT
                end
                @printf("TL_ACCUMULATORS %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
