# Detent 시험 모델의 기준해 오차, Simscape 차이와 사건 수를 검증한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include("detent_fixtures.jl")
using .DetentFixtures

@testset "Driveline Detent 기준해" begin
    # B1: 작업 037의 독립 128비트 RK4 및 두 단계 외삽 기준해와 비교한다 (atol = 1e-3 rtol).
    # 한계는 DOPRI5, BDF, NDF 순이며 각 튜플에는 rtol 1e-6, 1e-8, 1e-10에 대한 값이 있다 (시제품 측정의 3배를 유효 숫자 1개로 올림).
    # B2: Simscape R2026a ode15s 차이 한계 (rtol 1e-10 결과, 시제품 최대의 3배).
    # B3: 시제품에서 검증한 사건 수 (rtol 1e-10의 세 방법 모두).
    cases = (
        ("N1", ((5e-6, 6e-8, 9e-10), (6e-4, 6e-6, 8e-8), (3e-4, 3e-6, 4e-8)), 8e-8, 70),
        ("N2", ((6e-6, 7e-8, 6e-10), (5e-5, 2e-6, 2e-8), (3e-5, 7e-7, 2e-8)), 2e-8, 94),
        ("N3", ((2e-4, 3e-6, 3e-8), (2e-2, 2e-4, 8e-7), (8e-3, 3e-5, 4e-7)), 8e-6, 100),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for (name, reference_limits, simscape_limit, expected_events) in cases
        reference = detent_reference(name)
        simscape = detent_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                system = build_detent_system(name)
                result = simulate(system, method; t_end=detent_end_s(name), n_steps=DETENT_STEPS)
                outputs = detent_outputs(result, name)
                reference_error = detent_relative_error(outputs, reference)
                simscape_error = detent_relative_error(outputs, simscape)
                event_count = length(result.events)
                @printf("DETENT %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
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
