# ARGESIM C21 줄 진자의 사건 시각, 반동과 고정 간격 수렴 차수를 검증한다.

using Printf
using NuriSystem
using NuriODE: DormandPrince, BDF, NDF

include("rope_pendulum_fixtures.jl")
using .RopePendulumFixtures

function pendulum_apex_events(result)
    return [event for event in result.events if event.block == "pendulum" && event.index == 3]
end

function pendulum_stop_apex(apex_events)
    return findfirst(apex_events) do event
        outputs = event.outputs["pendulum"]
        return outputs[8] == 1.0 && abs(outputs[5]) <= π / 10
    end
end

function benchmark_pendulum_basic(reference_events)
    reference_times_s = pendulum_reference_times_s(reference_events, 10.0)
    reference_stop_s = only(event.time_s for event in reference_events if event.kind == "stop")
    reference_apex = [event for event in reference_events if event.kind == "apex"]
    reference_stop_apex = findfirst(event -> event.time_s == reference_stop_s, reference_apex)
    # 256비트 테일러 급수와 닫힌 낙하 해(C21 CSV)를 기준으로 쓴다.
    # 각 오차 한계는 명세 표의 시제품 오차에 약 두 배의 여유를 둔 값이다.
    methods = (
        ("dopri5", DormandPrince, (2e-5, 6e-8, 5e-10)),
        ("bdf", BDF, (4e-5, 6e-7, 1.2e-8)),
        ("ndf", NDF, (7e-5, 3e-7, 1.1e-8)),
    )
    system = pendulum_system()
    for (name, method_type, limits_s) in methods
        for (rtol, limit_s) in zip((1e-6, 1e-8, 1e-10), limits_s)
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
            result = simulate(system, method; t_end=10.0, n_steps=1000)
            falls = length(event_times(result, "pendulum"; index=1))
            swings = length(event_times(result, "pendulum"; index=2))
            apex_events = pendulum_apex_events(result)
            @test (falls, swings, length(apex_events)) == (1, 1, 7)
            error_s = maximum(abs.(pendulum_measured_times_s(result) .- reference_times_s))
            @test error_s <= limit_s
            stop_apex = pendulum_stop_apex(apex_events)
            @test stop_apex == reference_stop_apex
            stop_time_s = apex_events[stop_apex].time_s
            @printf("PENDULUM B1 %s rtol=%.0e F=%d S=%d apex=%d error=%.9e stop=%.12f\n",
                name, rtol, falls, swings, length(apex_events), error_s, stop_time_s)
        end
    end
end

function benchmark_pendulum_publications(kick_cases, method)
    result = simulate(pendulum_system(), method; t_end=10.0, n_steps=1000)
    apex_events = pendulum_apex_events(result)
    stop_time_s = apex_events[pendulum_stop_apex(apex_events)].time_s
    # Modelica는 7.5962714 s이며 자체 기준해와 8자리까지 맞아 1e-7 s를 한계로 쓴다.
    # Simulink의 7.5965376 s는 자체 기준해와 차이가 있어 기록만 한다.
    modelica_error_s = abs(stop_time_s - 7.5962714)
    simulink_error_s = abs(stop_time_s - 7.5965376)
    @test modelica_error_s <= 1e-7
    @printf("PENDULUM B2 stop=%.12f modelica_error=%.9e simulink_error=%.9e\n",
        stop_time_s, modelica_error_s, simulink_error_s)

    # Disselkamp 외(SNE 28(2), 2018) 표 6의 γ는 소수 넷째 자리로 반올림되어 있다.
    published = (-21.9911, -10.1501, -14.1982)
    @test length(kick_cases) == length(published)
    for (kick_case, factor) in zip(kick_cases, published)
        error = abs(kick_case.factor - factor)
        @test error <= 5e-5
        @printf("PENDULUM B2 case=%s gamma=%.12f modelica_error=%.9e\n",
            kick_case.name, kick_case.factor, error)
    end
end

function benchmark_pendulum_kicks(reference_events, kick_cases, method)
    reference_fall = only(event for event in reference_events if event.kind == "F")
    reference_angle_rad, reference_rate_rad_s = reference_fall.values
    reference_amplitude_rad = abs(mod(reference_angle_rad, 2π) - π)
    for kick_case in kick_cases
        block = RopePendulum(; kick_factor=kick_case.factor)
        result = simulate(pendulum_system(block), method; t_end=14.0, n_steps=1400)
        kicks = pendulum_kick_events(result)
        @test length(kicks) == 1
        kick = only(kicks)
        fall = first(event for event in result.events if event.index == 1 && event.time_s > kick.time_s)
        outputs = fall.outputs["pendulum"]
        amplitude_rad = abs(outputs[5])
        if kick_case.name == "i"
            # 처음 낙하의 기준 각도와 각속도를 재현한다. 명세의 한계는 각각 1e-6이다.
            angle_error_rad = abs(amplitude_rad - reference_amplitude_rad)
            rate_error_rad_s = abs(abs(outputs[2]) - abs(reference_rate_rad_s))
            @test angle_error_rad <= 1e-6
            @test rate_error_rad_s <= 1e-6
            @printf("PENDULUM B3 case=%s kicks=%d angle_error=%.9e rate_error=%.9e\n",
                kick_case.name, length(kicks), angle_error_rad, rate_error_rad_s)
        else
            # 기준 CSV의 이동 거리 π 또는 3π 뒤 최고점에서 낙하한다.
            # 1e-6 rad 한계는 시제품 최고점 오차 1.3e-7~1.8e-7 rad에 여유를 둔 값이다.
            distance_rad = abs(outputs[1] - kick.outputs["pendulum"][1])
            distance_error_rad = abs(distance_rad - kick_case.distance_rad)
            @test amplitude_rad >= π - 1e-6
            @test distance_error_rad <= 1e-6
            @printf("PENDULUM B3 case=%s kicks=%d amplitude=%.12f distance_error=%.9e\n",
                kick_case.name, length(kicks), amplitude_rad, distance_error_rad)
        end
    end
end

function benchmark_pendulum_fixed(reference_events)
    reference_times_s = pendulum_reference_times_s(reference_events, 8.0)
    # 8 s 전의 F, S 및 꼭대기 다섯 시각을 자체 기준해와 비교한다.
    # 한계는 시제품 최세 격자의 4.95e-7 s와 1.82e-11 s 및 이론 차수 2와 4에 여유를 둔다.
    methods = (
        ("heun", Heun(), (2e-3, 1e-3, 5e-4, 2.5e-4), 1.9, 5.5e-7),
        ("rk4", RK4(), (1e-2, 5e-3, 2.5e-3, 1.25e-3), 3.8, 2.0e-11),
    )
    system = pendulum_system()
    for (name, method, steps_s, minimum_order, limit_s) in methods
        previous_error_s = NaN
        for dt in steps_s
            result = simulate(system, method; t_end=8.0, n_steps=round(Int, 8.0 / dt))
            falls = length(event_times(result, "pendulum"; index=1))
            swings = length(event_times(result, "pendulum"; index=2))
            apices = length(event_times(result, "pendulum"; index=3))
            @test (falls, swings, apices) == (1, 1, 5)
            error_s = maximum(abs.(pendulum_measured_times_s(result) .- reference_times_s))
            order_text = "-"
            if isfinite(previous_error_s)
                # 이웃 격자의 걸음 비가 2이므로 p = log₂(e_이전 / e_현재)다.
                order = log2(previous_error_s / error_s)
                @test order >= minimum_order
                order_text = @sprintf("%.4f", order)
            end
            @printf("PENDULUM B4 %s h=%.9e error=%.9e order=%s F=%d S=%d apex=%d\n",
                name, dt, error_s, order_text, falls, swings, apices)
            previous_error_s = error_s
        end
        @test previous_error_s <= limit_s
    end
end

@testset "ARGESIM C21 줄 진자" begin
    reference_events = read_pendulum_events()
    kick_cases = read_pendulum_kicks()
    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    benchmark_pendulum_basic(reference_events)
    benchmark_pendulum_publications(kick_cases, method)
    benchmark_pendulum_kicks(reference_events, kick_cases, method)
    benchmark_pendulum_fixed(reference_events)
end
