# 정상 상태에서 시작하는 풀이를 검증한다.

@testset "정상 상태에서 시작" begin
    # 되먹임이 있는 1차 계 dx/dt = u − 2x, u = 3 + (t > 0.5의 계단 1). 시작 상태는 3/2다.
    function first_order_system(x0)
        system = BlockSystem()
        add_block!(system, "input", Step(0.5, 3.0, 4.0))
        add_block!(system, "sum", Sum([1, -1]))
        add_block!(system, "state", Integrator(x0))
        connect!(system, ("input", 1), ("sum", 1))
        add_block!(system, "feedback", Gain(2.0))
        connect!(system, ("state", 1), ("feedback", 1))
        connect!(system, ("feedback", 1), ("sum", 2))
        connect!(system, ("sum", 1), ("state", 1))
        return system
    end
    method = BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-12)
    for x0 in (0.0, -1e6)
        result = simulate(first_order_system(x0), method; t_end=2.0, n_steps=20, steady_start=true)
        expected = [t <= 0.5 ? 1.5 : 2 - 0.5 * exp(-2 * (t - 0.5)) for t in result.t]
        @test result.outputs["state"][1, :] ≈ expected atol=1e-7
    end
    @test simulate(first_order_system(0.0), method; t_end=2.0, n_steps=20).outputs["state"][1, 1] == 0

    # 처음부터 정확히 정상 상태 (모든 미분이 0)여도 끝까지 찾는다.
    resting = BlockSystem()
    add_block!(resting, "state", Integrator(0.0))
    add_block!(resting, "feedback", Gain(-2.0))
    connect!(resting, ("state", 1), ("feedback", 1))
    connect!(resting, ("feedback", 1), ("state", 1))
    @test iszero(simulate(resting, method; t_end=1.0, n_steps=2, steady_start=true).outputs["state"])

    # 일정한 속도로 도는 축의 각도: 속도는 정상 상태 (1.5)에서, 각도는 초기값 0.25에서 시작한다.
    turning = first_order_system(0.0)
    add_block!(turning, "angle", Integrator(0.25))
    connect!(turning, ("state", 1), ("angle", 1))
    result = simulate(turning, method; t_end=0.4, n_steps=4, steady_start=true)
    @test result.outputs["state"][1, :] ≈ fill(1.5, 5) atol=1e-7
    @test result.outputs["angle"][1, :] ≈ 0.25 .+ 1.5 .* result.t atol=1e-7

    # 일정한 입력을 받는 적분기가 다른 상태를 움직이면 정상 상태가 없다.
    drifting = BlockSystem()
    add_block!(drifting, "input", Constant(1.0))
    add_block!(drifting, "state", Integrator(0.0))
    add_block!(drifting, "next", Integrator(0.0))
    connect!(drifting, ("input", 1), ("state", 1))
    connect!(drifting, ("state", 1), ("next", 1))
    @test_throws NuriCore.ConvergenceError simulate(drifting, method; t_end=1.0, n_steps=2, steady_start=true)
end
