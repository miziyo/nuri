# Dog Clutch 시험 모델의 기준해 오차, Simscape 차이와 사건 수를 검증한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include("dog_clutch_fixtures.jl")
using .DogClutchFixtures

@testset "Driveline Dog Clutch 기준해" begin
    # B1: 작업 038의 독립 128비트 RK4 및 두 단계 외삽 기준해와 비교한다 (atol = 1e-3 rtol).
    # 한계는 DOPRI5, BDF, NDF 순이며 각 튜플에는 rtol 1e-6, 1e-8, 1e-10에 대한 값이 있다 (시제품 측정의 3배를 유효 숫자 1개로 올림).
    # B2: Simscape R2026a ode15s 차이 한계 (rtol 1e-10 결과, 시제품 최대의 3배).
    # B3: 시제품에서 검증한 사건 수 (rtol 1e-10의 세 방법 모두, 계단 블록 사건 포함).
    cases = (
        ("G1", ((6e-8, 4e-9, 3e-11), (5e-6, 2e-8, 7e-10), (6e-6, 3e-8, 9e-10)), 9e-10, 4),
        ("G2", ((8e-6, 1e-7, 1e-9), (4e-5, 8e-7, 3e-8), (2e-5, 6e-7, 2e-8)), 2e-8, 4),
        ("G3", ((4e-6, 3e-8, 8e-10), (2e-5, 3e-7, 6e-9), (1e-5, 3e-7, 6e-9)), 7e-9, 4),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for (name, reference_limits, simscape_limit, expected_events) in cases
        reference = dog_clutch_reference(name)
        simscape = dog_clutch_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                system = build_dog_clutch_system(name)
                result = simulate(system, method; t_end=dog_clutch_end_s(name), n_steps=DOG_CLUTCH_STEPS)
                outputs = dog_clutch_outputs(result)
                reference_error = dog_clutch_relative_error(outputs, reference)
                simscape_error = dog_clutch_relative_error(outputs, simscape)
                event_count = length(result.events)
                @printf("DOG_CLUTCH %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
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
