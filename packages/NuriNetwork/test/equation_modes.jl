# 식 부품의 모드 전환과 속도 맞춤 (작업 238c).

using NuriODE: BDF

@testset "058i: 식 부품의 모드" begin
    solve(network; t_end, n_steps) = begin
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        simulate(system, BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-11); t_end, n_steps)
    end

    # 절점에서 힘 (식)을 빼는 부품.
    pull(force) = EquationComponent(; ports=["b: translational"], equations=String[], flows=Dict("b.f" => force))

    # 1. 바닥에 튀는 공: x″ = −g, 바닥에서 v⁺ = −0.8 v⁻. 튀는 시각은 등비수열이다.
    bounce = EquationComponent(; ports=["R: translational", "C: translational"], states=Dict("x" => 1.0),
        variables=Dict("f" => 0.0), equations=["der(x) == R.v - C.v", "(mode == 1 ? f : R.v - C.v) == 0"],
        flows=Dict("R.f" => "f", "C.f" => "-f"), modes=["free"],
        transitions=["free -> free: x < 0 && R.v - C.v < 0; velocity = -0.8 * (R.v - C.v)"], outputs=Dict("x" => "x"))
    network = PhysicalNetwork()
    add_component!(network, "ball", Mass(; mass_kg=2.0), "ball")
    add_component!(network, "weight", pull("2.0 * 9.81"), "ball")
    add_component!(network, "stop", bounce, "ball", "ground")
    result = solve(network; t_end=2.0, n_steps=400)
    function height(t)
        time_s, speed = sqrt(2 / 9.81), 0.8 * sqrt(2 * 9.81)
        t < time_s && return 1 - 9.81 * t^2 / 2
        while t > time_s + 2 * speed / 9.81
            time_s += 2 * speed / 9.81
            speed *= 0.8
        end
        return speed * (t - time_s) - 9.81 * (t - time_s)^2 / 2
    end
    @test maximum(abs, result.outputs["net"][end, :] .- height.(result.t)) < 1e-6
    @test length(result.events) >= 3

    # 2. 정지 마찰 5 N을 넘으면 미끄러진다: 힘 10 t, 점성 2 N·s/m, 질량 1 kg이면 t > 0.5에서 v = 5 (t − 0.5)다.
    friction = EquationComponent(; ports=["R: translational", "C: translational"], variables=Dict("f" => 0.0),
        equations=["(mode == 1 ? R.v - C.v : f - 2 * (R.v - C.v)) == 0"], flows=Dict("R.f" => "f", "C.f" => "-f"),
        modes=["stuck", "leaving", "sliding"], transitions=["stuck -> leaving: f > 5 || f < -5",
            "leaving -> sliding: R.v - C.v > 1e-3 || R.v - C.v < -1e-3",
            "sliding -> stuck: R.v - C.v > -1e-3 && R.v - C.v < 1e-3; velocity = 0"],
        outputs=Dict("m" => "mode", "v" => "R.v - C.v"))
    network = PhysicalNetwork()
    add_component!(network, "body", Mass(; mass_kg=1.0), "body")
    add_component!(network, "push", pull("-10 * t"), "body")
    add_component!(network, "friction", friction, "body", "ground")
    result = solve(network; t_end=1.0, n_steps=100)
    mode, velocity = eachrow(result.outputs["net"][end-1:end, :])
    @test maximum(abs, velocity .- max.(0.0, 5 .* (result.t .- 0.5))) < 1e-7
    @test mode[1] == 1 && mode[end] == 3

    # 3. 두 물체 사이의 마찰이 멈추면 운동량을 나누어 함께 움직인다: (2·1 + 1·0) / 3.
    grip = EquationComponent(; ports=["R: translational", "C: translational"], variables=Dict("f" => 0.0),
        equations=["(mode == 1 ? f - 4 : R.v - C.v) == 0"], flows=Dict("R.f" => "f", "C.f" => "-f"),
        modes=["sliding", "stuck"], transitions=["sliding -> stuck: R.v - C.v < 0.1; velocity = 0"],
        outputs=Dict("a" => "R.v", "b" => "C.v"))
    network = PhysicalNetwork()
    add_component!(network, "first", Mass(; mass_kg=2.0, initial_velocity_m_s=1.0), "a")
    add_component!(network, "second", Mass(; mass_kg=1.0), "b")
    add_component!(network, "grip", grip, "a", "b")
    result = solve(network; t_end=0.5, n_steps=50)
    @test result.outputs["net"][end-1:end, end] ≈ [2 / 3, 2 / 3] rtol = 1e-9

    # 4. 정지 마찰로 붙은 물체는 충격을 받지 않는다: 멈춤 장치에 부딪힌 물체만 튀고 위의 물체는 그대로 간다.
    network = PhysicalNetwork()
    add_component!(network, "cart", Mass(; mass_kg=10.0, initial_velocity_m_s=-0.5), "cart")
    add_component!(network, "load", Mass(; mass_kg=2.0, initial_velocity_m_s=-0.5), "load")
    add_component!(network, "friction", friction, "cart", "load")
    add_component!(network, "stop", bounce, "cart", "ground")
    result = solve(network; t_end=2.0 + 1e-7, n_steps=1)
    @test result.outputs["net"][2, end] ≈ 0.4 + 0.5 atol = 1e-5

    # 5. 잘못 쓴 전환.
    broken(; modes=["a", "b"], transitions, equations=["y == mode"]) = EquationComponent(; ports=String[],
        variables=Dict("y" => 0.0), equations, modes, transitions)
    @test_throws "must look like" broken(; transitions=["a to b"])
    @test_throws "not in modes" broken(; transitions=["a -> c: y > 0"])
    @test_throws "transition conditions" broken(; transitions=["a -> b: y == 0"])
    @test_throws "different names" broken(; modes=["a", "a"], transitions=["a -> a: y > 0"])
    @test_throws "transitions with a velocity" broken(; transitions=["a -> b: y > 0; velocity = 0"])
end
