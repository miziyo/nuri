# 클러치 모델의 기준해 오차, Simscape 차이와 사건 수를 검증한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include("clutch_fixtures.jl")
using .ClutchFixtures

@testset "Driveline 클러치 기준해" begin
    # B1: 작업 032의 독립 128비트 RK4 및 Richardson 외삽 기준해와 비교한다.
    # 한계는 DOPRI5, BDF, NDF 순이며 각 튜플에는 rtol 1e-6, 1e-8, 1e-10에 대한 값이 있다.
    # B2: Simscape R2026a ode15s 차이 한계 (C6은 Simscape가 잠기는 순간 초기화에 실패해 없다).
    # B3: 시제품에서 검증한 사건 수 (C5, C6은 작업 035의 문턱 감시 함수 사건을 포함한다).
    cases = (
        ("C1", ((2e-6, 3e-8, 2e-10), (3e-5, 6e-7, 2e-8), (3e-5, 6e-7, 2e-8)), 9e-9, 8),
        ("C2", ((8e-6, 2e-7, 2e-9), (2e-5, 3e-7, 6e-9), (7e-6, 2e-7, 6e-9)), 6e-9, 5),
        ("C3", ((6e-6, 2e-7, 2e-9), (2e-5, 8e-7, 2e-8), (3e-5, 8e-7, 2e-8)), 2e-8, 7),
        ("C4", ((3e-6, 3e-8, 3e-10), (5e-5, 2e-6, 3e-8), (5e-5, 1e-6, 3e-8)), 3e-8, 8),
        ("C5", ((7e-5, 6e-7, 2e-8), (4e-5, 7e-7, 2e-8), (3e-5, 7e-7, 2e-8)), 3e-8, 7),
        ("C6", ((3e-5, 5e-7, 9e-9), (2e-5, 5e-7, 1e-8), (2e-5, 5e-7, 2e-8)), nothing, 6),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for (name, reference_limits, simscape_limit, expected_events) in cases
        reference = clutch_reference(name)
        simscape = simscape_limit === nothing ? nothing : clutch_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                base_method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                method = clutch_method(name, base_method)
                system = build_clutch_system(name)
                result = simulate(system, method; t_end=clutch_end_s(name), n_steps=CLUTCH_STEPS)
                outputs = clutch_outputs(result, name)
                reference_error = clutch_relative_error(outputs, reference)
                event_count = length(result.events)
                if simscape === nothing
                    simscape_text = "none"
                else
                    simscape_error = clutch_relative_error(outputs, simscape)
                    simscape_text = @sprintf("%.9e", simscape_error)
                end
                @printf("CLUTCH %s %s rtol=%.0e reference=%.9e simscape=%s events=%d\n",
                    name, solver, rtol, reference_error, simscape_text, event_count)
                @test reference_error <= reference_limits[method_index][tolerance_index]
                if rtol == 1e-10
                    if simscape !== nothing
                        @test clutch_relative_error(outputs, simscape) <= simscape_limit
                    end
                    @test event_count == expected_events
                end
            end
        end
    end
end
