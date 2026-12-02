# Cone Clutch 모델의 기준해 오차, Simscape 차이와 사건 수를 검증한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include("cone_fixtures.jl")
using .ConeFixtures

@testset "Driveline Cone Clutch 기준해" begin
    # B1: 작업 034의 독립 128비트 RK4 및 두 단계 외삽 기준해와 비교한다 (atol = 1e-3 rtol).
    # 한계는 DOPRI5, BDF, NDF 순이며 각 튜플에는 rtol 1e-6, 1e-8, 1e-10에 대한 값이 있다 (시제품 측정의 3배를
    # 유효 숫자 1개로 올린 값. 3배가 올림 값에 1% 안으로 가까운 K3 DOPRI5 1e-10, K4 DOPRI5 1e-8과 1e-10은 한 단계 더 올렸다).
    # B2: Simscape R2026a ode15s 차이 한계 (rtol 1e-10 결과, 시제품 최대의 3배).
    # B3: 시제품에서 검증한 사건 수 (rtol 1e-10의 세 방법 모두). K1은 작업 035의 문턱 사건 2개를 포함한다.
    cases = (
        ("K1", ((2e-5, 5e-7, 4e-9), (2e-5, 4e-7, 6e-9), (2e-5, 4e-7, 7e-9)), 7e-9, 5),
        ("K2", ((5e-6, 5e-8, 5e-10), (6e-5, 2e-6, 3e-8), (6e-5, 2e-6, 3e-8)), 2e-8, 5),
        ("K3", ((6e-8, 5e-10, 2e-11), (3e-5, 6e-7, 2e-8), (3e-5, 5e-7, 2e-8)), 1e-8, 11),
        ("K4", ((1e-7, 4e-10, 6e-12), (4e-5, 9e-7, 3e-8), (4e-5, 9e-7, 3e-8)), 2e-8, 6),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for (name, reference_limits, simscape_limit, expected_events) in cases
        reference = cone_reference(name)
        simscape = cone_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                system = build_cone_system(name)
                result = simulate(system, method; t_end=cone_end_s(name), n_steps=CONE_STEPS)
                outputs = cone_outputs(result, name)
                reference_error = cone_relative_error(outputs, reference)
                simscape_error = cone_relative_error(outputs, simscape)
                event_count = length(result.events)
                @printf("CONE %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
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
