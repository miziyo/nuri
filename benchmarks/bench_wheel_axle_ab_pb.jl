# Wheel and Axle (AB-PB) 모델을 독립 기준해와 Simscape 기록으로 검증한다.
module WheelAxleABPBBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("wheel_axle_ab_pb_fixtures.jl")
using .WheelAxleABPBFixtures

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)

@testset "057e. Wheel and Axle (AB-PB) W1, W2" begin
    for name in WHEEL_AXLE_AB_PB_MODELS
        system = build_wheel_axle_ab_pb_system(name)
        # B1은 선형 ODE의 행렬 지수 (wheel_axle_ab_pb_reference.m), B2는 Simscape ode15s 기록 (rtol 1e-10, atol 1e-13).
        reference = wheel_axle_ab_pb_reference(name)
        simscape = wheel_axle_ab_pb_reference(name; simscape=true)
        reference_limits = getproperty(WHEEL_AXLE_AB_PB_REFERENCE_LIMITS, Symbol(name))
        simscape_limit = getproperty(WHEEL_AXLE_AB_PB_SIMSCAPE_LIMITS, Symbol(name))
        for (method_index, (label, method_type)) in enumerate(METHODS)
            for (tolerance_index, rtol) in enumerate(TOLERANCES)
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=wheel_axle_ab_pb_end_s(name), n_steps=WHEEL_AXLE_AB_PB_STEPS)
                outputs = result.outputs["net"]
                reference_error = wheel_axle_ab_pb_relative_error(outputs, reference.outputs)
                simscape_field = "-"
                if rtol == 1e-10
                    simscape_error = wheel_axle_ab_pb_relative_error(outputs, simscape.outputs)
                    simscape_field = @sprintf("%.9e", simscape_error)
                    @test simscape_error <= simscape_limit
                end
                @printf("WHEEL_AXLE_AB_PB %s %s rtol=%.0e reference=%.9e simscape=%s\n",
                    name, label, rtol, reference_error, simscape_field)
                @test reference_error <= reference_limits[method_index][tolerance_index]
            end
        end
    end
end

end
