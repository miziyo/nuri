# 작업 409: 작동기 4개 (Valve Actuator, Proportional and Servo-Valve Actuator, 2-Position, 3-Position).
# 기준값은 Simscape R2026a (ode15s, RelTol 1e-8)에서 잰 값이다.

# 신호 블록 하나를 입력 계단으로 돌려 시각 times의 출력을 반환한다.
function run_actuator(actuator, steps, times; network=false)
    system = BlockSystem()
    for (k, input_steps) in enumerate(steps)
        signs = ones(Int, length(input_steps))
        add_block!(system, "sum$k", Sum(signs))
        for (n, (t_step, before, after)) in enumerate(input_steps)
            add_block!(system, "step$k$n", Step(t_step, before, after; zero_crossing=true))
            connect!(system, ("step$k$n", 1), ("sum$k", n))
        end
    end
    block = actuator
    if network
        physical = PhysicalNetwork()
        add_component!(physical, "actuator", actuator)
        block = NetworkBlock(physical)
    end
    add_block!(system, "actuator", block)
    for k in eachindex(steps)
        connect!(system, ("sum$k", 1), ("actuator", k))
    end
    t_end = last(times)
    result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-14); t_end,
        n_steps=length(times) - 1)
    return vec(result.outputs["actuator"])
end

@testset "409. Valve Actuator (H): 포화 뒤 1차 지연" begin
    times = [0.0, 0.005, 0.01, 0.02, 0.05]
    # 같은 걸음을 쓰려고 기록 시각은 0.005 s 간격으로 잡는다.
    grid = collect(0.0:0.005:0.05)
    picks = [1, 2, 3, 5, 11]
    for (command, expected) in ((5.0, [0, 9.83673e-4, 1.58030e-3, 2.16166e-3, 2.48316e-3]),
            (20.0, [0, 1.96735e-3, 3.16060e-3, 4.32332e-3, 4.96631e-3]))
        values = run_actuator(ValveActuatorH(), [[(0.0, command, command)]], grid; network=true)
        @test values[picks] ≈ expected rtol = 1e-5 atol = 1e-12
    end
    @test length(times) == length(picks)
end

@testset "409. Proportional and Servo-Valve Actuator (H): 2차 폐루프와 오차 포화" begin
    grid = collect(0.0:0.001:0.02)
    picks = [1, 2, 3, 6, 11, 21]
    for (command, expected) in (
            (1e-3, [0, 7.91135e-5, 2.61577e-4, 8.60451e-4, 1.09829e-3, 9.91927e-4]),
            (1e-2, [0, 7.91135e-4, 2.61577e-3, 8.60452e-3, 1.09829e-2, 9.91927e-3]),
            (1.0, [0, 0.0240972, 0.0832143, 0.357868, 0.889104, 1.00294]),
            (10.0, [0, 0.0240972, 0.0832143, 0.357868, 0.906324, 2.03581]))
        values = run_actuator(ProportionalServoValveActuatorH(), [[(0.0, command, command)]], grid; network=true)
        @test values[picks] ≈ expected rtol = 2e-5 atol = 1e-12
    end
    @test_throws ArgumentError ProportionalServoValveActuatorH(; saturation=0)
end

@testset "409. 2-Position Valve Actuator: 멈춤, 2차, 직선 구간과 중단" begin
    # 0.01 s에 켜고 0.31 s에 끈다 (24 V).
    grid = collect(0.0:0.01:0.51)
    values = run_actuator(TwoPositionValveActuator(), [[(0.01, 0.0, 24.0), (0.31, 0.0, -24.0)]], grid)
    rising = [0, 0, 0, 0, 0, 1.33333e-4, 8.33333e-4, 2.13333e-3, 0.004, 0.006, 0.008]
    falling = [0.00986667, 0.00916667, 0.00786667, 0.006, 0.004, 0.002]
    expected = vcat(rising, fill(0.01, 24), falling, zeros(11))
    @test length(expected) == length(grid)
    @test values ≈ expected rtol = 1e-5 atol = 1e-9
    # 0.07 s에 끄면 그때 위치 2.13333e-3에서 거리 비례 시간 (0.021333 s)으로 돌아온다.
    grid = collect(0.0:0.001:0.1)
    values = run_actuator(TwoPositionValveActuator(), [[(0.01, 0.0, 24.0), (0.07, 0.0, -24.0)]], grid)
    for (time_s, expected_m) in ((0.07, 2.13333e-3), (0.077, 2.13333e-3), (0.078, 2.12222e-3), (0.080, 2.01597e-3),
            (0.085, 1.26667e-3), (0.090, 2.66667e-4), (0.091, 6.66667e-5), (0.092, 0.0))
        @test values[round(Int, time_s / 0.001) + 1] ≈ expected_m rtol = 1e-4 atol = 1e-9
    end
    # 처음부터 켜져 있으면 움직이지 않는다 (문턱을 지나지 않음).
    values = run_actuator(TwoPositionValveActuator(), [[(0.0, 24.0, 24.0)]], collect(0.0:0.05:0.5))
    @test all(iszero, values)
    @test_throws ArgumentError ThreePositionValveActuator(; initial_extended=true)
    @test_throws ArgumentError PositionValveActuator(; channel_count=3)
    @test_throws ArgumentError TwoPositionValveActuator(; switch_on_time_s=0)
end

@testset "409. 3-Position Valve Actuator: A에서 B로 바로 바꿈" begin
    # A 0.01~0.21, B 0.21~0.61.
    grid = collect(0.0:0.01:0.81)
    steps = [[(0.01, 0.0, 24.0), (0.21, 0.0, -24.0)], [(0.21, 0.0, 24.0), (0.61, 0.0, -24.0)]]
    values = run_actuator(ThreePositionValveActuator(), steps, grid)
    at(time_s) = values[round(Int, time_s / 0.01) + 1]
    @test at(0.11) ≈ 0.01 rtol = 1e-6
    @test at(0.24) ≈ 0.01 rtol = 1e-6
    for (time_s, expected_m) in ((0.25, 0.00973333), (0.26, 0.00833333), (0.27, 0.00573333), (0.28, 0.002),
            (0.29, -0.002), (0.30, -0.006), (0.31, -0.01), (0.65, -0.00986667), (0.71, 0.0))
        @test at(time_s) ≈ expected_m rtol = 1e-5 atol = 1e-9
    end
end

@testset "409. 3-Position Valve Actuator: t_on과 t_off가 다를 때 두 운동의 합" begin
    # t_on 0.1, t_off 0.05. A 복귀 (t_off)와 B 진출 (t_on)이 0.21에 함께 시작한다.
    grid = collect(0.0:0.005:0.81)
    steps = [[(0.01, 0.0, 24.0), (0.21, 0.0, -24.0)], [(0.21, 0.0, 24.0), (0.61, 0.0, -24.0)]]
    actuator = ThreePositionValveActuator(; switch_off_time_s=0.05)
    values = run_actuator(actuator, steps, grid)
    at(time_s) = values[round(Int, time_s / 0.005) + 1]
    for (time_s, expected_m) in ((0.045, 8.33333e-6), (0.225, 0.01), (0.23, 0.00986667), (0.235, 0.00916667),
            (0.24, 0.00786667), (0.245, 0.00599167), (0.25, 0.00386667), (0.255, 0.00159167),
            (0.26, -0.000833333), (0.265, -0.00140833), (0.27, -0.00213333), (0.275, -0.00300833), (0.28, -0.004),
            (0.31, -0.01), (0.625, -0.01), (0.63, -0.00986667), (0.645, -0.006), (0.66, 0.0))
        @test at(time_s) ≈ expected_m rtol = 1e-5 atol = 1e-9
    end
    # A와 B를 함께 켜면 움직이지 않는다.
    both = run_actuator(ThreePositionValveActuator(), [[(0.01, 0.0, 24.0), (0.3, 0.0, -24.0)],
        [(0.01, 0.0, 24.0), (0.3, 0.0, -24.0)]], collect(0.0:0.01:0.5))
    @test maximum(abs, both) <= 1e-15
end

@testset "409. Multiposition Valve Actuator: 시작 입력, 방향, 3위치 차례 운동" begin
    # 처음부터 켜져 있으면 t = 0부터 움직인다 (0.2 s에 끔).
    grid = collect(0.0:0.01:0.31)
    values = run_actuator(MultipositionValveActuator(), [[(0.0, 24.0, 24.0), (0.2, 0.0, -24.0)]], grid)
    @test values[5] ≈ 1.33333e-4 rtol = 1e-5
    @test values[11] ≈ 0.01 rtol = 1e-9
    @test values[31] ≈ 0.0 atol = 1e-12
    negative = run_actuator(MultipositionValveActuator(; orientation=:negative),
        [[(0.0, 24.0, 24.0), (0.2, 0.0, -24.0)]], grid)
    @test negative ≈ -values
    # 3위치 (t_off 0.05): A 복귀가 0.26에 끝난 뒤 B 진출을 시작한다.
    grid = collect(0.0:0.005:0.81)
    steps = [[(0.01, 0.0, 24.0), (0.21, 0.0, -24.0)], [(0.21, 0.0, 24.0), (0.61, 0.0, -24.0)]]
    values = run_actuator(MultipositionValveActuator(; position_count=3, switch_off_time_s=0.05), steps, grid)
    at(time_s) = values[round(Int, time_s / 0.005) + 1]
    for (time_s, expected_m) in ((0.26, 0.0), (0.29, 0.0), (0.295, -8.33333e-6), (0.36, -0.01), (0.63, -0.00986667),
            (0.66, 0.0))
        @test at(time_s) ≈ expected_m rtol = 1e-5 atol = 1e-9
    end
    # 기본값 (t_off 0.1): A 복귀가 0.31에 끝나고 B는 0.41에 −x_s다.
    values = run_actuator(MultipositionValveActuator(; position_count=3), steps, grid)
    for (time_s, expected_m) in ((0.245, 0.00999167), (0.25, 0.00986667), (0.28, 0.006), (0.30, 0.002),
            (0.345, -8.33333e-6), (0.41, -0.01))
        @test at(time_s) ≈ expected_m rtol = 1e-5 atol = 1e-9
    end
    @test_throws ArgumentError MultipositionValveActuator(; position_count=4)
end
