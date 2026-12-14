# 057c의 독립 기준해 오차, Simscape 차이와 사건 수를 검사한다.

using Test
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include("ab_pb_friction_stop_fixtures.jl")
using .ABPBFrictionStopFixtures

@testset "AB/PB 마찰과 한쪽 Hard Stop" begin
    # B1은 작업 030·031의 128비트 BigFloat RK4 기준해, B2는 Simscape R2026a ode15s 결과다.
    # B1과 B2의 한계 및 B3의 기대 사건 수는 057c 명세의 모델별 표를 그대로 사용한다.
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for (name, reference_limits, simscape_limit, expected_events) in AB_PB_FRICTION_STOP_CASES
        system = build_ab_pb_friction_stop_system(name)
        reference = ab_pb_friction_stop_reference(name)
        simscape = ab_pb_friction_stop_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=ab_pb_friction_stop_end_s(name), n_steps=AB_PB_FRICTION_STOP_STEPS)
                outputs = result.outputs["net"]
                reference_error = ab_pb_friction_stop_relative_error(outputs, reference)
                @test reference_error <= reference_limits[method_index][tolerance_index]
                if rtol == 1e-10
                    simscape_error = ab_pb_friction_stop_relative_error(outputs, simscape)
                    event_count = length(result.events)
                    @printf("AB_PB_FRICTION_STOP %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
                        name, solver, rtol, reference_error, simscape_error, event_count)
                    @test simscape_error <= simscape_limit
                    @test event_count == expected_events
                else
                    @printf("AB_PB_FRICTION_STOP %s %s rtol=%.0e reference=%.9e simscape=- events=-\n",
                        name, solver, rtol, reference_error)
                end
            end
        end
    end
end
