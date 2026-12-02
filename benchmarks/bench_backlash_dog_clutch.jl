# Dog Clutch Dynamic with backlash 시험 모델 BK1~BK3의 기준해 오차, Simscape 차이, 사건 수와
# Simscape 검은 상자 시험 9개의 재현을 검증한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include("backlash_dog_clutch_fixtures.jl")
using .BacklashDogClutchFixtures

@testset "Driveline Dog Clutch Dynamic with backlash 기준해" begin
    # B1: 독립 128비트 BigFloat RK4 두 단계 외삽 기준해와 비교한다 (atol = 1e-3 rtol).
    # 한계는 DOPRI5, BDF, NDF 순이며 각 튜플에는 rtol 1e-6, 1e-8, 1e-10에 대한 값이 있다 (시제품 측정의 3배를 유효 숫자 1개로 올림).
    # B2: Simscape R2026a ode15s 차이 한계 (rtol 1e-10 결과, 시제품 최대의 3배).
    # B3: 시제품에서 검증한 사건 수 (rtol 1e-10의 세 방법 모두, 블록 사건 포함).
    cases = (
        ("BK1", ((8e-5, 8e-7, 5e-9), (2e-3, 3e-5, 3e-7), (4e-4, 2e-5, 2e-7)), 3e-7, 20),
        ("BK2", ((5e-7, 2e-8, 2e-10), (2e-4, 2e-6, 3e-8), (9e-5, 2e-6, 4e-8)), 3e-8, 26),
        ("BK3", ((2e-6, 3e-8, 2e-9), (2e-3, 2e-5, 2e-7), (4e-4, 2e-5, 2e-7)), 2e-7, 157),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for (name, reference_limits, simscape_limit, expected_events) in cases
        reference = backlash_dog_clutch_reference(name)
        simscape = backlash_dog_clutch_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                system = build_backlash_dog_clutch_system(name)
                result = simulate(system, method; t_end=backlash_dog_clutch_end_s(name),
                    n_steps=BACKLASH_DOG_CLUTCH_STEPS)
                outputs = backlash_dog_clutch_outputs(result)
                reference_error = backlash_dog_clutch_relative_error(outputs, reference)
                simscape_error = backlash_dog_clutch_relative_error(outputs, simscape)
                event_count = length(result.events)
                @printf("BACKLASH_DOG_CLUTCH %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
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

@testset "Driveline Dog Clutch Dynamic with backlash 검은 상자 시험" begin
    # B4: Simscape 검은 상자 시험 9개 (rtol 1e-10, atol 1e-13, 기록 1001개). 사건 시각과 1e-9 s 안의 기록은 뺀다.
    # 한계는 시제품 측정 최대의 3배를 유효 숫자 1개로 올림 (토크는 1e-12, X는 1e-15보다 작게 하지 않는다).
    # 토크 한계는 DOPRI5, BDF 순이다. 뺀 기록 수는 시제품에서 잰 값 이하여야 한다.
    cases = (
        ("K1", (1e-12, 1e-12), 1e-15, 0),
        ("L3", (1e-12, 1e-12), 1e-15, 3),
        ("L8", (4e-12, 4e-12), 1e-15, 1),
        ("D7", (2e-12, 2e-12), 3e-11, 0),
        ("D8", (1e-12, 1e-12), 2e-11, 0),
        ("E6", (1e-12, 1e-12), 9e-11, 0),
        ("R2", (1e-12, 1e-12), 5e-11, 0),
        ("R4", (1e-12, 1e-12), 4e-11, 0),
        ("G1", (6e-6, 2e-4), 1e-15, 0),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF))
    for (name, torque_limits, position_limit, expected_skipped) in cases
        table = backlash_probe_table(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
            system = build_backlash_probe_system(name)
            result = simulate(system, method; t_end=backlash_probe_end_s(name), n_steps=BACKLASH_PROBE_STEPS)
            torque_difference, position_difference, skipped = backlash_probe_differences(result, table)
            @printf("BACKLASH_PROBE %s %s torque=%.9e x=%.9e skipped=%d\n", name, solver, torque_difference,
                position_difference, skipped)
            @test torque_difference <= torque_limits[method_index]
            @test position_difference <= position_limit
            @test skipped <= expected_skipped
        end
    end
end
