# 줄 진자의 흔들림, 낙하, 사건 전환, 반동과 케이스 실행을 검증한다.

using NuriODE: DormandPrince

include(joinpath(@__DIR__, "..", "..", "..", "benchmarks", "rope_pendulum_fixtures.jl"))
using .RopePendulumFixtures

function pendulum_vertical_return_time_s()
    return setprecision(BigFloat, 256) do
        damping_rate_1_s = parse(BigFloat, "0.6")
        gravity_m_s2 = parse(BigFloat, "9.81")
        length_m = BigFloat(1)
        left_s = BigFloat(0)
        right_s = BigFloat(2)
        # y(t) + l = 2l − gt/c + g(1 − exp(−ct))/c²의 근을 이분법으로 구한다.
        for iteration in 1:250
            middle_s = (left_s + right_s) / 2
            height_above_bottom_m = 2 * length_m - gravity_m_s2 * middle_s / damping_rate_1_s -
                gravity_m_s2 * expm1(-damping_rate_1_s * middle_s) / damping_rate_1_s^2
            if height_above_bottom_m > 0
                left_s = middle_s
            else
                right_s = middle_s
            end
        end
        return (left_s + right_s) / 2
    end
end

@testset "줄 진자" begin
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    @testset "작은 진폭" begin
        block = RopePendulum(; angle0_rad=π + 1e-3, rate0_rad_s=0.0)
        result = simulate(pendulum_system(block), method; t_end=6.0, n_steps=600)
        damped_rate_rad_s = sqrt(block.gravity_m_s2 / block.length_m -
            (block.damping_kg_s / (2 * block.mass_kg))^2)
        expected_apex_times_s = [n * π / damped_rate_rad_s for n in 1:5]
        apex_times_s = event_times(result, "pendulum"; index=3)
        @test length(apex_times_s) == 5
        @test all(abs(actual - expected) <= 3e-7 for (actual, expected) in
            zip(apex_times_s, expected_apex_times_s))
        @test isempty(event_times(result, "pendulum"; index=1))
    end

    @testset "낙하로 시작" begin
        block = RopePendulum(; angle0_rad=0.0, rate0_rad_s=0.0)
        result = simulate(pendulum_system(block), method; t_end=2.0, n_steps=200)
        swing_time_s = only(event_times(result, "pendulum"; index=2))
        @test first(signal(result, "pendulum", 8)) == 0.0
        @test abs(swing_time_s - pendulum_vertical_return_time_s()) <= 1e-12
        @test last(signal(result, "pendulum", 8)) == 1.0
        @test abs(last(signal(result, "pendulum", 5))) <= 1e-12
        @test abs(last(signal(result, "pendulum", 2))) <= 1e-12
    end

    @testset "전환" begin
        block = RopePendulum()
        mode = NuriSystem.simulation_internal_state(block)
        state = initial_state(block)
        inputs = Float64[]
        before = zeros(8)
        after = zeros(8)
        state[1] = 1.0
        state[2] = 2.0
        NuriSystem.simulation_output!(before, block, state, inputs, 0.0, mode, nothing)
        apply_event!(state, block, inputs, 0.0, 1, mode)
        NuriSystem.simulation_output!(after, block, state, inputs, 0.0, mode, nothing)
        @test mode.falling
        @test all(abs(after[i] - before[i]) <= 1e-12 for i in 1:4)

        length_m = block.length_m
        angle_rad = 2.5 + 2π
        state = [angle_rad, 0.0, length_m * sin(2.5), 1.0, length_m * cos(2.5), -0.5]
        expected_rate_rad_s = (state[5] * state[4] - state[3] * state[6]) / length_m^2
        NuriSystem.simulation_output!(before, block, state, inputs, 0.0, mode, nothing)
        apply_event!(state, block, inputs, 0.0, 2, mode)
        NuriSystem.simulation_output!(after, block, state, inputs, 0.0, mode, nothing)
        @test !mode.falling
        @test abs(state[1] - angle_rad) <= 1e-12
        @test abs(state[2] - expected_rate_rad_s) <= 1e-12
        @test all(abs(after[i] - before[i]) <= 1e-12 for i in 3:4)
    end

    @testset "반동 없음과 있음" begin
        block = RopePendulum()
        @test n_events(block) == 3
        @test event_terminal(block) == [true, true, false]

        reference_events = read_pendulum_events()
        reference_stop_s = only(event.time_s for event in reference_events if event.kind == "stop")
        reference_kick_s = first(event.time_s for event in reference_events
            if event.kind == "bottom" && event.time_s > reference_stop_s)
        factor = only(kick.factor for kick in read_pendulum_kicks() if kick.name == "ii")
        block = RopePendulum(; kick_factor=factor)
        result = simulate(pendulum_system(block), method; t_end=10.0, n_steps=1000)
        kick = only(pendulum_kick_events(result))
        @test abs(kick.time_s - reference_kick_s) <= 1e-8
        fall = first(event for event in result.events if event.index == 1 && event.time_s > kick.time_s)
        @test abs(abs(fall.outputs["pendulum"][5]) - π) <= 1e-6
    end

    @testset "케이스 파일" begin
        path = joinpath(@__DIR__, "..", "..", "..", "examples", "system", "c21_pendulum.toml")
        case = load_case(path)
        # 예제에 명시한 허용 오차와 기록 격자로 API와 비교한다.
        case_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        expected = simulate(pendulum_system(), case_method; t_end=10.0, n_steps=1000)
        @test run_case(case) == expected
        case.params["block"][1]["masss"] = 1.5
        @test_throws ArgumentError run_case(case)
    end

    @testset "검사 오류" begin
        @test_throws ArgumentError RopePendulum(; mass_kg=0)
        @test_throws ArgumentError RopePendulum(; length_m=-1)
        @test_throws ArgumentError RopePendulum(; damping_kg_s=-0.1)
        @test_throws ArgumentError RopePendulum(; kick_amplitude_rad=0)
        @test_throws ArgumentError RopePendulum(; angle0_rad=NaN)
    end
end
