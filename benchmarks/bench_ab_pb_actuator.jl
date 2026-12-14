# 각도·길이 구동기 모델을 독립 기준해와 Simscape 기록으로 검증한다.
module ABPBActuatorBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("ab_pb_actuator_fixtures.jl")
using .ABPBActuatorFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "057d. 각도·길이 구동기 R1, R2, L1, L2" begin
    for name in AB_PB_ACTUATOR_MODELS
        system = build_ab_pb_actuator_system(name)
        # B1은 선형 ODE의 행렬 지수 (ab_pb_actuator_reference.m), B2는 Simscape ode15s 기록 (rtol 1e-10, atol 1e-13).
        reference = ab_pb_actuator_reference(name)
        simscape = ab_pb_actuator_reference(name; simscape=true)
        reference_limits = getproperty(AB_PB_ACTUATOR_REFERENCE_LIMITS, Symbol(name))
        simscape_limit = getproperty(AB_PB_ACTUATOR_SIMSCAPE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=ab_pb_actuator_end_s(name), n_steps=AB_PB_ACTUATOR_STEPS)
                outputs = result.outputs["net"]
                reference_error = ab_pb_actuator_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10
                    simscape_error = ab_pb_actuator_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= simscape_limit
                end
                @printf("AB_PB_ACTUATOR %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= reference_limits[method_index][tolerance_index]
            end
        end
    end
end

end
