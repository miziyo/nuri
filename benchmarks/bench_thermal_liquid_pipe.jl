# 열액체 관과 기계 변환기 모델을 독립 기준해와 Simscape 기록으로 검증한다.
module ThermalLiquidPipeBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("thermal_liquid_pipe_fixtures.jl")
using .ThermalLiquidPipeFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "059b. 열액체 관과 기계 변환기 P1, C1" begin
    for name in THERMAL_LIQUID_PIPE_MODELS
        system = build_thermal_liquid_pipe_system(name)
        # B1은 ode89 독립 기준해 (thermal_liquid_pipe_reference.m, RelTol 1e-13), B2는 Simscape ode15s 기록 (rtol 1e-10, atol 1e-10).
        reference = thermal_liquid_pipe_record(name; simscape=false)
        simscape = thermal_liquid_pipe_record(name)
        reference_limits = getproperty(THERMAL_LIQUID_PIPE_REFERENCE_LIMITS, Symbol(name))
        simscape_limit = getproperty(THERMAL_LIQUID_PIPE_SIMSCAPE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=getproperty(THERMAL_LIQUID_PIPE_END_S, Symbol(name)), n_steps=THERMAL_LIQUID_PIPE_STEPS)
                outputs = result.outputs["net"]
                reference_error = thermal_liquid_pipe_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10
                    simscape_error = thermal_liquid_pipe_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= simscape_limit
                end
                @printf("THERMAL_LIQUID_PIPE %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= reference_limits[method_index][tolerance_index]
            end
        end
    end
end

end
