# Dog Clutch Friction clutch approximation 시험 모델 FC1~FC3의 기준해 오차, Simscape 차이, 사건 수와
# Simscape 검은 상자 시험 11개의 재현을 검증한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include("friction_dog_clutch_fixtures.jl")
using .FrictionDogClutchFixtures

@testset "Driveline Dog Clutch Friction clutch approximation 기준해" begin
    # B1: 독립 128비트 BigFloat RK4 두 단계 외삽 기준해와 비교한다 (atol = 1e-3 rtol).
    # 한계는 DOPRI5, BDF, NDF 순이며 각 튜플에는 rtol 1e-6, 1e-8, 1e-10에 대한 값이 있다 (시제품 측정의 3배를 유효 숫자 1개로 올림).
    # B2: Simscape R2026a ode15s 차이 한계 (rtol 1e-10 결과, 시제품 최대의 3배).
    # B3: 시제품에서 검증한 사건 수 (rtol 1e-10의 세 방법, 블록 사건 포함). FC1의 사건 수는 rtol마다 10~12다
    #     (λ → 0인 2.4 s 둘레에서 반올림 토크로 생기는 잠김과 풀림).
    cases = (
        ("FC1", ((2e-7, 4e-9, 4e-11), (7e-6, 9e-8, 1e-9), (2e-5, 9e-8, 2e-9)), 3e-9, 11),
        ("FC2", ((6e-6, 3e-8, 2e-10), (2e-4, 3e-6, 9e-8), (1e-4, 4e-6, 9e-8)), 2e-7, 15),
        ("FC3", ((8e-6, 2e-7, 2e-9), (3e-5, 6e-7, 2e-8), (2e-5, 6e-7, 2e-8)), 2e-8, 7),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for (name, reference_limits, simscape_limit, expected_events) in cases
        reference = friction_dog_clutch_reference(name)
        simscape = friction_dog_clutch_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                system = build_friction_dog_clutch_system(name)
                result = simulate(system, method; t_end=friction_dog_clutch_end_s(name),
                    n_steps=FRICTION_DOG_CLUTCH_STEPS)
                outputs = friction_dog_clutch_outputs(result)
                reference_error = friction_dog_clutch_relative_error(outputs, reference)
                simscape_error = friction_dog_clutch_relative_error(outputs, simscape)
                event_count = length(result.events)
                @printf("FRICTION_DOG_CLUTCH %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
                    name, solver, rtol, reference_error, simscape_error, event_count)
                @test reference_error <= reference_limits[method_index][tolerance_index]
                if rtol == 1e-10
                    @test event_count == expected_events
                    @test simscape_error <= simscape_limit
                end
            end
        end
    end
end

@testset "Driveline Dog Clutch Friction clutch approximation 검은 상자 시험" begin
    # B4: Simscape 검은 상자 시험 11개 (rtol 1e-10, atol 1e-13, 기록 1001개). 사건 시각과 1e-9 s 안의 기록은 뺀다.
    # 한계는 시제품 측정 최대 (DOPRI5와 BDF)의 3배를 유효 숫자 1개로 올림 (토크는 1e-10, X와 ω는 1e-12보다 작게 하지 않는다).
    # 시험 CSV는 유효 숫자 15개라 토크 1000 둘레에서 5e-11이 기록 정밀도다. conserving의 토크 차이가 큰 이유는 미끄러짐 토크
    # λ(X) T_max의 기울기 1000/0.007 = 1.4e5 N·m/m라 X 차이 1e-12가 1.4e-7이 되기 때문이다.
    # 각 튜플은 (이름, 토크 한계 [N·m], X 한계 [m], ω 한계 [rad/s], 사건 수, 뺀 기록 수)다.
    cases = (
        ("G1", 2e-10, 1e-12, 1e-12, 1, 0),
        ("G3", 2e-10, 1e-12, 2e-8, 1, 0),
        ("G5", 2e-10, 1e-12, 8e-11, 4, 2),
        ("G6", 2e-10, 1e-12, 4e-8, 2, 0),
        ("H1", 7e-7, 7e-12, 3e-9, 4, 0),
        ("H2", 1e-10, 1e-12, 5e-12, 0, 0),
        ("H5", 1e-10, 5e-12, 6e-12, 1, 0),
        ("H6", 7e-7, 2e-11, 3e-9, 9, 1),
        ("H9", 2e-6, 3e-11, 7e-8, 4, 0),
        ("B1", 7e-7, 5e-12, 2e-9, 5, 1),
        ("B2", 1e-10, 2e-11, 2e-12, 2, 1),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF))
    for (name, torque_limit, position_limit, velocity_limit, expected_events, expected_skipped) in cases
        table = friction_probe_table(name)
        for (solver, method_type) in methods
            method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
            system = build_friction_probe_system(name)
            result = simulate(system, method; t_end=friction_probe_end_s(name), n_steps=FRICTION_PROBE_STEPS)
            torque_difference, position_difference, velocity_difference, skipped =
                friction_probe_differences(result, table)
            # 링이 마찰 한계가 0인 자리로 빠지는 순간 (H6)에는 반올림 크기의 토크 (약 1e-16)로 잠김과 풀림이 함께 생길 수 있다.
            # 출력은 바뀌지 않으므로 같은 순간의 사건은 하나로 센다.
            event_count = length(unique(event.time_s for event in result.events))
            @printf("FRICTION_PROBE %s %s torque=%.9e x=%.9e w=%.9e skipped=%d events=%d\n", name, solver,
                torque_difference, position_difference, velocity_difference, skipped, event_count)
            @test torque_difference <= torque_limit
            @test position_difference <= position_limit
            @test velocity_difference <= velocity_limit
            @test skipped <= expected_skipped
            @test event_count == expected_events
        end
    end
end
