# Synchronizer와 Double-Sided Synchronizer 시험 모델 SY1~SY6, DS1~DS3의 기준해 오차, Simscape 차이, 사건 수와
# 처음 상태 시험 모델 SI1~SI4, DY1, DY2, DY4, DY5의 Simscape 재현을 검증한다.

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf

include("synchronizer_fixtures.jl")
using .SynchronizerFixtures

@testset "Driveline Synchronizer 기준해와 Simscape" begin
    # B1: 손 조립 회로망의 DOPRI5 rtol 1e-13 기준해와 비교한다 (atol = 1e-3 rtol).
    # 한계는 DOPRI5, BDF, NDF 순이며 각 튜플에는 rtol 1e-6, 1e-8, 1e-10에 대한 값이 있다 (손 조립 측정의 3배를 유효 숫자 1개로 올림).
    # B2: Simscape R2026a ode15s (RelTol 1e-10, 기록 301개)와의 차이 한계다. rtol 1e-10 결과를 비교하고 세 방법에 같은 한계를 쓴다
    #     (손 조립 rtol 1e-10 측정 세 방법의 최대 × 3, 유효 숫자 1개로 올림).
    # B3: rtol 1e-10의 사건 수 (DOPRI5, BDF, NDF, 블록 사건 포함). 마지막 값은 세 방법을 모두 검사하는지 여부다.
    #     SY3: 2.0068 s 뒤 cone 링이 뒤 멈춤 경계에 힘 없이 쉬어서 BDF와 NDF는 떠남과 닿음 사건 쌍을 더 낸다 (결과는 같다).
    #     SY4, SY6도 경계 사건 수가 방법에 따라 달라진 적이 있다 (결과는 B1 한계 안이다).
    #     그래서 SY3, SY4, SY6은 DOPRI5의 사건 수만 검사한다.
    cases = (
        ("SY1", ((6e-5, 8e-8, 4e-10), (4e-5, 7e-7, 2e-8), (3e-5, 7e-7, 9e-9)), 2e-7, (47, 47, 47), true),
        ("SY2", ((7e-4, 2e-6, 4e-9), (3e-4, 9e-6, 5e-8), (6e-4, 9e-6, 3e-7)), 3e-6, (55, 55, 55), true),
        ("SY3", ((5e-6, 7e-8, 5e-10), (5e-6, 8e-8, 7e-10), (4e-6, 6e-8, 2e-9)), 2e-9, (29, 30, 45), false),
        ("SY4", ((7e-6, 4e-7, 8e-10), (3e-5, 4e-7, 3e-9), (2e-5, 3e-7, 4e-9)), 5e-9, (44, 45, 44), false),
        ("SY5", ((4e-7, 3e-7, 8e-9), (4e-6, 7e-8, 8e-10), (4e-6, 5e-8, 9e-10)), 8e-9, (30, 30, 31), true),
        ("SY6", ((6e-5, 5e-8, 3e-10), (5e-5, 4e-7, 8e-9), (4e-5, 3e-7, 4e-9)), 2e-8, (12, 12, 12), false),
        ("DS1", ((8e-3, 8e-7, 4e-9), (9e-5, 2e-6, 2e-8), (8e-5, 7e-7, 4e-8)), 2e-7, (50, 51, 50), true),
        ("DS2", ((2e-5, 3e-7, 7e-10), (3e-5, 8e-7, 2e-8), (3e-5, 4e-7, 7e-8)), 8e-8, (63, 63, 63), true),
        ("DS3", ((3e-4, 7e-8, 7e-10), (4e-5, 7e-7, 1e-8), (3e-5, 4e-7, 8e-9)), 1e-7, (51, 50, 50), true),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    for (name, reference_limits, simscape_limit, expected_events, all_methods_checked) in cases
        reference = synchronizer_reference(name)
        simscape = synchronizer_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            for (tolerance_index, rtol) in enumerate((1e-6, 1e-8, 1e-10))
                method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
                system = build_synchronizer_system(name)
                result = simulate(system, method; t_end=SYNCHRONIZER_END_S, n_steps=SYNCHRONIZER_STEPS)
                outputs = synchronizer_outputs(result, name)
                reference_error = synchronizer_relative_error(outputs, reference)
                simscape_error = synchronizer_relative_error(outputs, simscape)
                event_count = length(result.events)
                @printf("SYNCHRONIZER %s %s rtol=%.0e reference=%.9e simscape=%.9e events=%d\n",
                    name, solver, rtol, reference_error, simscape_error, event_count)
                @test reference_error <= reference_limits[method_index][tolerance_index]
                if rtol == 1e-10
                    @test simscape_error <= simscape_limit
                    check_events = all_methods_checked
                    if method_index == 1
                        check_events = true
                    end
                    if check_events
                        @test event_count == expected_events[method_index]
                    end
                end
            end
        end
    end
end

@testset "Driveline Synchronizer 처음 상태 시험" begin
    # B4: Simscape 처음 상태 시험 8개 (ode15s RelTol 1e-10, 기록 3001개)와 DOPRI5, BDF (rtol 1e-10, atol 1e-13)의 차이다.
    # 한계는 손 조립 측정의 3배를 유효 숫자 1개로 올림, 사건 수는 (DOPRI5, BDF)다.
    # SI3 = SI4, DY1 = DY2, DY4 = DY5는 출력이 ==로 같다 (backlash와 dynamicmodal dog의 잠김 표시, 위치 0 dog의 잠김 표시는 효과가 없다).
    cases = (
        ("SI1", 5e-8, (43, 43)),
        ("SI2", 2e-8, (16, 17)),
        ("SI3", 3e-9, (15, 15)),
        ("SI4", 3e-9, (15, 15)),
        ("DY1", 2e-8, (12, 12)),
        ("DY2", 2e-8, (12, 12)),
        ("DY4", 2e-8, (27, 27)),
        ("DY5", 2e-8, (27, 27)),
    )
    methods = (("DOPRI5", DormandPrince), ("BDF", BDF))
    recorded = Dict{Tuple{String, String}, Matrix{Float64}}()
    for (name, simscape_limit, expected_events) in cases
        simscape = synchronizer_initial_state_simscape(name)
        for (method_index, (solver, method_type)) in enumerate(methods)
            method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
            system = build_initial_state_system(name)
            result = simulate(system, method; t_end=SYNCHRONIZER_END_S, n_steps=SYNCHRONIZER_INITIAL_STATE_STEPS)
            outputs = synchronizer_outputs(result, name)
            recorded[(name, solver)] = outputs
            simscape_error = synchronizer_relative_error(outputs, simscape)
            event_count = length(result.events)
            @printf("SYNCHRONIZER_INIT %s %s simscape=%.9e events=%d\n", name, solver, simscape_error, event_count)
            @test simscape_error <= simscape_limit
            @test event_count == expected_events[method_index]
        end
    end
    for (first_name, second_name) in (("SI3", "SI4"), ("DY1", "DY2"), ("DY4", "DY5"))
        for (solver, _) in methods
            @test recorded[(first_name, solver)] == recorded[(second_name, solver)]
        end
    end
end
