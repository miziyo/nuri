# 식 부품의 지연 함수 (작업 238b).

using NuriODE: BDF

@testset "058h: 식 부품의 지연 함수" begin
    run_component(component; t_end, n_steps=200, inputs=[]) = begin
        network = PhysicalNetwork()
        add_component!(network, "part", component)
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        for (k, block) in enumerate(inputs)
            add_block!(system, "u$k", block)
            connect!(system, ("u$k", 1), ("net", k))
        end
        simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-11); t_end, n_steps)
    end

    # 1. 일정한 지연: y(t) = sin(2 (t − 0.7)), 시작 전에는 −3.
    result = run_component(EquationComponent(; ports=String[], states=Dict("x" => 0.0), variables=Dict("y" => 0.0),
        equations=["der(x) == 2 * cos(2 * t)", "y == delay(x, 0.7, 1.0, -3)"], outputs=Dict("y" => "y")); t_end=4.0)
    exact = [t < 0.7 ? -3.0 : sin(2 * (t - 0.7)) for t in result.t]
    # 시작 시각의 경계는 반올림에 따라 어느 쪽도 될 수 있다.
    inside = abs.(result.t .- 0.7) .> 1e-9
    @test maximum(abs, result.outputs["net"][1, inside] .- exact[inside]) < 1e-6

    # 2. 시작 전의 값을 적지 않으면 첫 값 x(0) = 1을 쓴다. x' = −x(t − 1)은 구간마다 다항식이다.
    result = run_component(EquationComponent(; ports=String[], states=Dict("x" => 1.0),
        equations=["der(x) == -delay(x, 1, 1)"], outputs=Dict("x" => "x")); t_end=2.0)
    exact = [t <= 1 ? 1 - t : 1 - t + (t - 1)^2 / 2 for t in result.t]
    @test maximum(abs, result.outputs["net"][1, :] .- exact) < 1e-6

    # 3. 걸음보다 짧은 지연: x' = −x(t − τ), τ = 1e-4. 해는 exp(−λ t), λ = exp(λ τ)에 가깝다.
    result = run_component(EquationComponent(; ports=String[], states=Dict("x" => 1.0),
        equations=["der(x) == -delay(x, 1e-4, 1)"], outputs=Dict("x" => "x")); t_end=3.0)
    rate = foldl((rate, _) -> exp(rate * 1e-4), 1:20; init=1.0)
    # 시작 전의 값이 1이라 처음 τ 동안 차이 약 τ²/2가 생긴다.
    @test maximum(abs, result.outputs["net"][1, :] .- exp.(-rate .* result.t)) < 1e-6

    # 4. 지연 시간이 미지수: 길이 L = 1의 관을 속도 v = 0.5 + 0.2 cos t로 지난다. x(t) − x(t − τ) = L.
    pipe = EquationComponent(; ports=String[], inputs=["u"], states=Dict("x" => 0.0), variables=Dict("tau" => 1.0, "y" => 0.0),
        equations=["der(x) == 0.5 + 0.2 * cos(t)", "(x <= 1 ? tau - 0.99 * t : x - delay(x, tau, 5) - 1) == 0",
            "y == (x <= 1 ? 7 : delay(u, tau, 5, 7))"], outputs=Dict("a_tau" => "tau", "b_y" => "y"))
    result = run_component(pipe; t_end=10.0, inputs=[SineWave(; angular_frequency_rad_s=1.0)])
    distance(t) = 0.5 * t + 0.2 * sin(t)
    for (k, t) in enumerate(result.t)
        if abs(distance(t) - 1) < 1e-6
            continue
        elseif distance(t) < 1
            @test result.outputs["net"][2, k] == 7
        else
            tau = result.outputs["net"][1, k]
            @test abs(distance(t) - distance(t - tau) - 1) < 1e-6
            @test abs(result.outputs["net"][2, k] - sin(t - tau)) < 1e-6
        end
    end

    # 5. 같은 회로망을 두 번 풀어도 앞의 기록이 남지 않는다.
    network = PhysicalNetwork()
    add_component!(network, "part", EquationComponent(; ports=String[], states=Dict("x" => 1.0),
        equations=["der(x) == -delay(x, 1, 1)"], outputs=Dict("x" => "x")))
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    solve() = simulate(system, BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10); t_end=1.5, n_steps=30).outputs["net"]
    @test solve() == solve()

    # 6. 잘못 쓴 식.
    broken(text) = EquationComponent(; ports=String[], variables=Dict("y" => 0.0), equations=["y == $text"])
    @test_throws "delay needs" broken("delay(t, 1)")
    @test_throws "maximum delay" broken("delay(t, 1, t)")
    @test_throws "maximum delay" broken("delay(t, 1, 0)")
    @test_throws "delay time" broken("delay(t, 2, 1)")
end
