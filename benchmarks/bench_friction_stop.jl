# 마찰과 Hard Stop의 정확도, Simscape 차이, 사건 수를 검증한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include("friction_stop_fixtures.jl")
using .FrictionStopFixtures

@testset "마찰과 Hard Stop 기준해" begin
    # B1: 독립 128비트 RK4와 두 단계 Richardson 외삽 결과 (reference.jl).
    # 한계의 순서는 DOPRI5, BDF, NDF이고 각 튜플은 rtol 1e-6, 1e-8, 1e-10 순이다.
    # B2: 각 모델의 Simscape R2026a ode15s 차이 한계. B3: 시제품에서 검증한 사건 수.
    cases = (
        ("F1", ((2e-6, 2e-8, 2e-10), (5e-6, 4e-8, 7e-10), (7e-6, 5e-8, 2e-9)), 3e-9, 0),
        ("F2", ((5e-6, 3e-7, 2e-9), (2e-5, 5e-7, 9e-9), (2e-5, 6e-7, 8e-9)), 6e-9, 0),
        ("H1", ((8e-5, 9e-7, 2e-8), (3e-4, 5e-6, 2e-7), (2e-4, 8e-6, 2e-7)), 3e-7, 15),
        ("H2", ((2e-3, 2e-5, 2e-7), (2e-2, 4e-4, 9e-6), (4e-3, 3e-4, 8e-6)), 2e-5, 43),
        ("H3", ((9e-6, 3e-7, 4e-9), (6e-5, 1e-6, 2e-8), (5e-5, 9e-7, 3e-8)), 2e-8, 21),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for (name, reference_limits, simscape_limit, expected_events) in cases
        system = build_friction_stop_system(name)
        reference = friction_stop_reference(name)
        simscape = friction_stop_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=friction_stop_end_s(name), n_steps=FRICTION_STOP_STEPS)
                outputs = friction_stop_outputs(result)
                reference_error = friction_stop_relative_error(outputs, reference)
                simscape_error = friction_stop_relative_error(outputs, simscape)
                event_count = length(result.events)
                @printf("FRICTION_STOP %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
                    name, solver, rtol, reference_error, simscape_error, event_count)
                @test reference_error <= reference_limits[method_index][tolerance_index]
                if rtol == 1e-10
                    @test simscape_error <= simscape_limit
                    @test event_count == expected_events
                end
            end
        end
    end
end
