# 작업 501 굽은 관 시험 모델 B1 (TL), B2 (G), B3 (MA)를 독립 기준해와 (있으면) Simscape 기록으로 검증한다.
module PipeBendsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("pipe_bends_fixtures.jl")
using .PipeBendsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록과 비교하는 한계 (rtol 1e-10). 기록이 생긴 뒤 측정값으로 정한다.
const PIPE_BENDS_SIMSCAPE_LIMIT = 1e-6

@testset "501. 굽은 관 B1, B2, B3" begin
    for name in PIPE_BENDS_MODELS
        system = build_pipe_bends_system(name)
        reference = pipe_bends_reference(name)
        simscape = pipe_bends_simscape(name)
        if isnothing(simscape)
            println("PIPE_BENDS $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(PIPE_BENDS_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=PIPE_BENDS_END_S, n_steps=PIPE_BENDS_STEPS)
                outputs = result.outputs["net"]
                reference_error = pipe_bends_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = pipe_bends_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= PIPE_BENDS_SIMSCAPE_LIMIT
                end
                @printf("PIPE_BENDS %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
