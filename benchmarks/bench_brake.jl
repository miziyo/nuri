# 브레이크·디스크 클러치 모델의 기준해 오차, Simscape 차이와 사건 수를 검증한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include("brake_fixtures.jl")
using .BrakeFixtures

@testset "Driveline 브레이크와 디스크 클러치 기준해" begin
    # B1: 작업 033의 독립 128비트 RK4 및 Richardson 외삽 기준해와 비교한다 (atol = 1e-3 rtol).
    # 한계는 DOPRI5, BDF, NDF 순이며 각 튜플에는 rtol 1e-6, 1e-8, 1e-10에 대한 값이 있다 (시제품 측정의 3배).
    # B2: Simscape R2026a ode15s 차이 한계 (rtol 1e-10 결과).
    # B3: 시제품에서 검증한 사건 수 (rtol 1e-10의 세 방법 모두, D3은 작업 035의 문턱 감시 함수 사건을 포함한다).
    cases = (
        ("D1", ((2e-5, 3e-7, 2e-8), (2e-5, 3e-7, 6e-9), (2e-5, 3e-7, 8e-9)), 9e-9, 0),
        ("D2", ((2e-6, 2e-8, 2e-10), (3e-5, 6e-7, 2e-8), (3e-5, 6e-7, 2e-8)), 2e-8, 0),
        ("D3", ((3e-5, 3e-7, 8e-9), (2e-5, 4e-7, 7e-9), (9e-6, 4e-7, 7e-9)), 7e-9, 5),
        ("D4", ((2e-6, 2e-8, 2e-10), (4e-5, 8e-7, 2e-8), (3e-5, 8e-7, 2e-8)), 1e-8, 2),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for (name, reference_limits, simscape_limit, expected_events) in cases
        reference = brake_reference(name)
        simscape = brake_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                system = build_brake_system(name)
                result = simulate(system, method; t_end=brake_end_s(name), n_steps=BRAKE_STEPS)
                outputs = brake_outputs(result, name)
                reference_error = brake_relative_error(outputs, reference)
                simscape_error = brake_relative_error(outputs, simscape)
                event_count = length(result.events)
                @printf("BRAKE %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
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
