# 기체 관과 기계 변환기 모델을 독립 기준해와 Simscape 기록으로 검증한다.
module GasPipeBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("gas_pipe_fixtures.jl")
using .GasPipeFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "059d. 기체 관과 기계 변환기 GP1, GC1" begin
    for name in GAS_PIPE_MODELS
        system = build_gas_pipe_system(name)
        # 독립 기준해는 관·변환기 ODE의 ode89 해 (gas_pipe_reference.m, RelTol 1e-13), Simscape 기록은 ode15s (rtol 1e-10, atol 1e-13).
        reference = gas_pipe_record(name; simscape=false)
        simscape = gas_pipe_record(name)
        reference_limits = getproperty(GAS_PIPE_REFERENCE_LIMITS, Symbol(name))
        simscape_limit = getproperty(GAS_PIPE_SIMSCAPE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=getproperty(GAS_PIPE_END_S, Symbol(name)), n_steps=GAS_PIPE_STEPS)
                outputs = result.outputs["net"]
                reference_error = gas_pipe_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10
                    simscape_error = gas_pipe_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= simscape_limit
                end
                @printf("GAS_PIPE %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= reference_limits[method_index][tolerance_index]
            end
        end
    end
end

end
