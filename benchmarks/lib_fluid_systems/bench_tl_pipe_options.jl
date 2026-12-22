# 작업 501j Fluids Pipe (TL) 선택지 시험 모델 J1, J2, J3을 준정상 기준해와 (있으면) Simscape 기록으로 검증한다.
module TLPipeOptionsBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("tl_pipe_options_fixtures.jl")
using .TLPipeOptionsFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
# Simscape 기록과 비교하는 한계 (rtol 1e-10). Simscape 기록이 생기면 측정값의 4배로 정한다.
const TL_PIPE_OPTIONS_SIMSCAPE_LIMIT = 1e-6

@testset "501j. Fluids 관 (TL) 선택지 J1, J2, J3" begin
    for name in TL_PIPE_OPTIONS_MODELS
        system = build_tl_pipe_options_system(name)
        reference = tl_pipe_options_reference(name)
        simscape = tl_pipe_options_simscape(name)
        if isnothing(simscape)
            println("TL_PIPE_OPTIONS $name simscape=없음 (PC 큐 lib_fluid_systems.txt 대기)")
        end
        limits = getproperty(TL_PIPE_OPTIONS_REFERENCE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=TL_PIPE_OPTIONS_END_S, n_steps=TL_PIPE_OPTIONS_STEPS)
                outputs = result.outputs["net"]
                reference_error = tl_pipe_options_relative_error(outputs, reference.outputs; first_column=2)
                simscape_field = "-"
                if rtol == 1e-10 && !isnothing(simscape)
                    simscape_error = tl_pipe_options_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= TL_PIPE_OPTIONS_SIMSCAPE_LIMIT
                end
                @printf("TL_PIPE_OPTIONS %s %s rtol=%.0e reference=%.9e simscape=%s\n", name, label, rtol,
                    reference_error, simscape_field)
                @test reference_error <= limits[method_index][tolerance_index]
            end
        end
    end
end

end
