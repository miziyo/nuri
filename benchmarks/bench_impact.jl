# 충돌 모델의 기준해 오차, Simscape 차이와 사건 수를 검증한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include("impact_fixtures.jl")
using .ImpactFixtures

@testset "Hard Stop 충돌 기준해" begin
    # B1: 작업 031의 독립 128비트 RK4 및 Richardson 외삽 기준해와 비교한다.
    # 한계는 DOPRI5, BDF, NDF 순이며 각 튜플에는 rtol 1e-6, 1e-8, 1e-10에 대한 값이 있다.
    # B2: Simscape R2026a ode15s 차이 한계. B3: 시제품에서 검증한 사건 수.
    cases = (
        ("I1", ((7e-7, 2e-8, 6e-10), (5e-4, 5e-6, 6e-8), (3e-4, 6e-6, 6e-8)), 2e-7, 22),
        ("I2", ((9e-4, 2e-5, 1e-7), (5e-3, 2e-4, 2e-6), (4e-3, 2e-4, 2e-6)), 2e-6, 7),
        ("I3", ((8e-6, 2e-7, 4e-10), (2e-4, 4e-6, 5e-8), (2e-4, 3e-6, 5e-8)), 1e-7, 7),
        ("I4", ((4e-6, 7e-8, 8e-10), (9e-5, 8e-7, 7e-8), (3e-4, 3e-6, 7e-8)), 4e-8, 5),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for (name, reference_limits, simscape_limit, expected_events) in cases
        system = build_impact_system(name)
        reference = impact_reference(name)
        simscape = impact_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=impact_end_s(name), n_steps=IMPACT_STEPS)
                outputs = impact_outputs(result, name)
                reference_error = impact_relative_error(outputs, reference)
                simscape_error = impact_relative_error(outputs, simscape)
                event_count = length(result.events)
                @printf("IMPACT %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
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
