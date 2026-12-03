# Dog Clutch Dynamic modal 시험 모델 MD1~MD3의 기준해 오차, Simscape 차이, 사건 수와
# Simscape 검은 상자 시험 16개의 재현을 검증한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include("modal_dog_clutch_fixtures.jl")
using .ModalDogClutchFixtures

@testset "Driveline Dog Clutch Dynamic modal 기준해" begin
    # B1: 독립 128비트 BigFloat RK4 두 단계 외삽 기준해와 비교한다 (atol = 1e-3 rtol).
    # 한계는 DOPRI5, BDF, NDF 순이며 각 튜플에는 rtol 1e-6, 1e-8, 1e-10에 대한 값이 있다 (시제품 측정의 3배를 유효 숫자 1개로 올림).
    # B2: Simscape R2026a ode15s 차이 한계 (rtol 1e-10 결과, 시제품 최대의 3배).
    # B3: 시제품에서 검증한 사건 수 (세 방법과 세 rtol 모두, 블록 사건 포함).
    # MD3은 `modal_dog_clutch_method`로 최대 걸음 t_end / 50을 준다.
    cases = (
        ("MD1", ((3e-6, 2e-8, 6e-11), (8e-5, 6e-7, 4e-9), (6e-5, 9e-7, 2e-8)), 7e-8, 12),
        ("MD2", ((6e-6, 1e-7, 6e-10), (2e-5, 5e-7, 1e-8), (2e-5, 5e-7, 1e-8)), 2e-8, 6),
        ("MD3", ((3e-8, 6e-10, 5e-12), (4e-6, 8e-8, 2e-9), (3e-6, 7e-8, 2e-9)), 3e-9, 6),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for (name, reference_limits, simscape_limit, expected_events) in cases
        reference = modal_dog_clutch_reference(name)
        simscape = modal_dog_clutch_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                base_method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                method = modal_dog_clutch_method(name, base_method)
                system = build_modal_dog_clutch_system(name)
                result = simulate(system, method; t_end=modal_dog_clutch_end_s(name),
                    n_steps=MODAL_DOG_CLUTCH_STEPS)
                outputs = modal_dog_clutch_outputs(result)
                reference_error = modal_dog_clutch_relative_error(outputs, reference)
                simscape_error = modal_dog_clutch_relative_error(outputs, simscape)
                event_count = length(result.events)
                @printf("MODAL_DOG_CLUTCH %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
                    name, solver, rtol, reference_error, simscape_error, event_count)
                @test reference_error <= reference_limits[method_index][tolerance_index]
                @test event_count == expected_events
                if rtol == 1e-10
                    @test simscape_error <= simscape_limit
                end
            end
        end
    end
end

@testset "Driveline Dog Clutch Dynamic modal 검은 상자 시험" begin
    # B4: Simscape 검은 상자 시험 16개 (rtol 1e-10, atol 1e-13, 기록 1001개). 사건 시각과 1e-9 s 안의 기록은 뺀다.
    # FA~FH의 기준 CSV는 prototypes/048-modal-front-start/front_reference.m에서 만들었다 (ode15s RelTol 1e-10, AbsTol 1e-12).
    # 한계는 시제품 측정 최대 (DOPRI5와 BDF)의 3배를 유효 숫자 1개로 올림 (토크는 1e-14, X와 ω는 1e-12보다 작게 하지 않는다).
    # 각 튜플은 (이름, 토크 한계 [N·m], X 한계 [m], ω 한계 [rad/s], 사건 수, 뺀 기록 수)다.
    cases = (
        ("N3", 1e-14, 9e-12, 1e-12, 2, 0),
        ("N6", 1e-14, 2e-11, 2e-12, 2, 0),
        ("Q1", 1e-14, 9e-12, 1e-12, 2, 0),
        ("Q4", 1e-14, 8e-12, 1e-12, 1, 0),
        ("Q6", 1e-14, 2e-10, 1e-12, 1, 0),
        ("S2", 1e-14, 9e-12, 2e-12, 4, 1),
        ("S4", 1e-14, 7e-12, 1e-12, 3, 1),
        ("S6", 1e-14, 9e-12, 6e-12, 5, 1),
        ("FA", 1e-14, 7e-12, 1e-12, 2, 0),
        ("FB", 1e-14, 4e-12, 1e-12, 0, 0),
        ("FC", 1e-14, 1e-12, 1e-12, 0, 0),
        ("FD", 1e-14, 1e-12, 1e-12, 0, 0),
        ("FE", 1e-14, 5e-12, 1e-12, 0, 0),
        ("FF", 1e-14, 5e-12, 1e-12, 0, 0),
        ("FG", 1e-14, 5e-12, 1e-12, 0, 0),
        ("FH", 1e-14, 2e-11, 1e-12, 2, 0),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF))
    for (name, torque_limit, position_limit, velocity_limit, expected_events, expected_skipped) in cases
        table = modal_probe_table(name)
        for (solver, method_type) in methods
            method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
            system = build_modal_probe_system(name)
            result = simulate(system, method; t_end=modal_probe_end_s(name), n_steps=MODAL_PROBE_STEPS)
            torque_difference, position_difference, velocity_difference, skipped =
                modal_probe_differences(result, table)
            event_count = length(result.events)
            @printf("MODAL_PROBE %s %s torque=%.9e x=%.9e w=%.9e skipped=%d events=%d\n", name, solver,
                torque_difference, position_difference, velocity_difference, skipped, event_count)
            @test torque_difference <= torque_limit
            @test position_difference <= position_limit
            @test velocity_difference <= velocity_limit
            @test skipped <= expected_skipped
            @test event_count == expected_events
        end
    end
end
