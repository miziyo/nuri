# Pipe (IL) 모델을 독립 기준해와 Simscape 기록으로 검증한다.
module PipeILBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("pipe_il_fixtures.jl")
using .PipeILFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "058b. Pipe (IL) P1, P2" begin
    for name in PIPE_IL_MODELS
        system = build_pipe_il_system(name)
        # B1은 관 압력·유량 ODE의 ode89 독립 기준해 (pipe_il_reference.m, RelTol 1e-13), B2는 Simscape ode15s 기록 (rtol 1e-10, atol 1e-13).
        reference = pipe_il_reference(name)
        simscape = pipe_il_reference(name; simscape=true)
        reference_limits = getproperty(PIPE_IL_REFERENCE_LIMITS, Symbol(name))
        simscape_limit = getproperty(PIPE_IL_SIMSCAPE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=getproperty(PIPE_IL_END_S, Symbol(name)), n_steps=PIPE_IL_STEPS)
                outputs = result.outputs["net"]
                reference_error = pipe_il_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10
                    simscape_error = pipe_il_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= simscape_limit
                end
                @printf("PIPE_IL %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= reference_limits[method_index][tolerance_index]
            end
        end
    end
end

end
