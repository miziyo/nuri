# SC1·SC2의 센서 출력을 독립 BigFloat 기준해와 Simscape ode15s 결과에 비교한다.

using Printf
using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate

include("slider_crank_fixtures.jl")
using .SliderCrankFixtures: traced_slider_crank, slider_crank_outputs, slider_crank_reference,
    slider_crank_simscape, slider_crank_relative_error, SLIDER_CRANK_STOP_S, SLIDER_CRANK_STEPS

@testset "029. Slider-Crank 기준해와 Simscape" begin
    # B1: BigFloat RK4 Richardson 외삽 CSV. 한계는 시제품 오차의 3배를 올림한 명세 값이다.
    # 열은 DOPRI5, BDF, NDF 순서이며 각 튜플은 rtol 1e-6, 1e-8, 1e-10 순서다.
    cases = (
        ("SC1", 0, ((9e-6, 1e-7, 2e-9), (9e-6, 2e-7, 4e-9), (9e-6, 2e-7, 4e-9))),
        ("SC2", 1, ((3e-6, 2e-8, 2e-10), (2e-5, 4e-7, 1e-8), (2e-5, 4e-7, 1e-8))),
    )
    methods = (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))
    for (name, expected_count, limits) in cases
        system, trace = traced_slider_crank(name)
        reference = slider_crank_reference(name)
        simscape = slider_crank_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                result = simulate(system, method; t_end=SLIDER_CRANK_STOP_S, n_steps=SLIDER_CRANK_STEPS)
                outputs = slider_crank_outputs(result)
                reference_error = slider_crank_relative_error(outputs, reference)
                simscape_error = slider_crank_relative_error(outputs, simscape)
                count = SliderCrankFixtures.dependent_count(trace)
                @printf("SLIDER %s %s rtol=%.0e reference=%.9e simscape=%.9e dependent=%d\n",
                    name, solver, rtol, reference_error, simscape_error, count)
                @test reference_error <= limits[method_index][tolerance_index]
                # B2: rtol 1e-10에서 Simscape CSV와 상대 차이 1e-8 이하.
                if rtol == 1e-10
                    @test simscape_error <= 1e-8
                end
                # B3: SC2에만 크랭크와 추가 관성의 각속도를 묶는 제약 하나가 있다.
                @test count == expected_count
            end
        end
    end
end
