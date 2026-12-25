# 식을 글로 적는 부품을 해석해, 같은 식의 기존 부품, 중심 차분 야코비안, 잘못된 글의 오류로 확인한다.

using NuriODE: BDF
import NuriNetwork: EquationComponent, LocalView, NetworkPoint, evaluate!, component_internals, component_states,
    component_outputs!, time_derivative!, LookupTable, table_value

@testset "식 부품" begin
    accurate = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
    # 회로망 하나를 풀어 (시각, 출력)을 돌려준다.
    function solve_parts(parts...; t_end, n_steps=20, signals=system -> nothing)
        network = PhysicalNetwork()
        for (name, component, nodes...) in parts
            add_component!(network, name, component, nodes...)
        end
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        signals(system)
        result = simulate(system, accurate; t_end, n_steps)
        return result.t, result.outputs["net"]
    end
    capacitor(; start=5.0) = EquationComponent(; ports=["p: electrical", "n: electrical"], parameters=Dict("C" => 1e-3),
        states=Dict("vc" => start), variables=Dict("i" => 0.0), flows=Dict("p.i" => "i", "n.i" => "-i"),
        equations=["p.v - n.v == vc", "i == C * der(vc)"])

    @testset "1. RC 방전: v = V₀ e^(−t/RC)" begin
        t, outputs = solve_parts(("C1", capacitor(), "a", "ground"), ("R1", Resistor(; resistance_Ohm=1000), "a", "ground"),
            ("V", VoltageSensor(), "a", "ground"); t_end=2.0)
        @test maximum(abs.(outputs[1, :] .- 5 .* exp.(-t))) < 1e-7
    end

    @testset "2. 전압원에 나란한 축전기 (종속 상태): i = C dv/dt" begin
        # v = 2 sin(2π t)이면 전원 전류는 C · 4π cos(2π t)다. 전류계는 축전기와 줄지어 있다.
        source = ACVoltageSource(; amplitude_V=2, shift_deg=0, frequency_Hz=1)
        t, outputs = solve_parts(("source", source, "a", "ground"), ("I", CurrentSensor(), "a", "b"),
            ("C1", capacitor(; start=0.0), "b", "ground"); t_end=1.0)
        @test maximum(abs.(outputs[1, :] .- 1e-3 * 4pi .* cos.(2pi .* t))) < 1e-7
    end

    @testset "3. 신호 포트의 대수 고리를 회로 식과 함께 푼다" begin
        # y = 1 + x/2, x = y/3 + t → x = (1/3 + t)/(1 − 1/6).
        first_part = EquationComponent(; ports=["x: signal_in", "y: signal_out"], equations=["y == 1 + x / 2"],
            outputs=Dict("x" => "x"))
        second_part = EquationComponent(; ports=["y: signal_in", "x: signal_out"], equations=["x == y / 3 + t"])
        t, outputs = solve_parts(("first", first_part, "x", "y"), ("second", second_part, "y", "x"); t_end=3.0, n_steps=5)
        @test outputs[1, :] ≈ (1 / 3 .+ t) ./ (5 / 6) rtol = 1e-12
    end

    @testset "4. 새 분야: 두 저장소 사이의 이동" begin
        # n₁' = −k (e₁ − e₂), e = n/c → e₁ − e₂ = (e₁ − e₂)(0) e^(−2 k t/c).
        store(start) = EquationComponent(; ports=["A: custom ion"], parameters=Dict("c" => 2.0), states=Dict("n" => start),
            flows=Dict("A.q" => "der(n)"), equations=["A.e == n / c"], outputs=Dict("level" => "A.e"))
        link = EquationComponent(; ports=["A: custom ion", "B: custom ion"], equations=String[],
            definitions=Dict("q" => "0.3 * (A.e - B.e)"), flows=Dict("A.q" => "q", "B.q" => "-q"))
        t, outputs = solve_parts(("one", store(6.0), "a"), ("two", store(2.0), "b"), ("link", link, "a", "b"); t_end=4.0)
        @test maximum(abs.(outputs[1, :] .- outputs[2, :] .- 2 .* exp.(-0.3 .* t))) < 1e-7
        @test all(isapprox.(outputs[1, :] .+ outputs[2, :], 4.0; atol=1e-10))
    end

    # 미지수 하나씩 중심 차분한 값과 비교한다. 상대 차이의 최댓값을 돌려준다.
    function jacobian_error(component, z, x, t; inputs=Float64[])
        n_ports = length(z) - component_internals(component)
        view = LocalView(collect(1:n_ports), n_ports+1:length(z), 1:length(x), 1:length(inputs), 1:0, 1:0)
        size_z = length(z)
        function residual_at(z, t)
            residual, jacobian = zeros(size_z), zeros(size_z, size_z)
            evaluate!(residual, jacobian, component, view, NetworkPoint(z, x, inputs, t), 0)
            return residual, jacobian
        end
        exact = residual_at(z, t)[2]
        worst = 0.0
        for k in eachindex(z)
            step = 1e-6 * max(1, abs(z[k]))
            above, below = copy(z), copy(z)
            above[k] += step
            below[k] -= step
            difference = (residual_at(above, t)[1] .- residual_at(below, t)[1]) ./ (above[k] - below[k])
            worst = max(worst, maximum(abs.(difference .- exact[:, k]) ./ max.(1, abs.(difference))))
        end
        rate = zeros(size_z)
        time_derivative!(rate, component, view, NetworkPoint(z, x, inputs, t), 0)
        difference = (residual_at(z, t + 1e-6)[1] .- residual_at(z, t - 1e-6)[1]) ./ 2e-6
        return max(worst, maximum(abs.(difference .- rate) ./ max.(1, abs.(difference))))
    end

    @testset "5. 모든 함수의 편미분이 중심 차분과 같다" begin
        formulas = ["a + 2 * b - a * b / 3", "a^2.5 + b^3 + 2^a + a^b", "sqrt(a) + exp(b) + log(a) + log10(a * b)",
            "sin(a) * cos(b) + tan(a / 4)", "asin(b / 9) + acos(b / 9) * a + atan(a) + atan2(a, -b)",
            "sinh(a) + cosh(b) + tanh(a * b)", "abs(-a) + min(a, b, 9) + max(a, b)", "sign(a) * floor(b) + ceil(a) * a",
            "a > b && a > 0 ? a * b : a / b", "!(a > b) || a == 9 ? a^2 : b^2", "1 < a < 2 ? 7 * a : sin(t) * a",
            "lookup(gx, line, a) + lookup(gx, line, 9 * b, \"nearest\")", "lookup(gx, gy, plane, a, b)", "a * exp(-t) + u1 * b",
            "row[2] * a + pi * b"]
        parameters = Dict{String, Any}("gx" => [0.0, 1.0, 3.0], "line" => [1.0, 4.0, 2.0], "gy" => [0.0, 2.0],
            "plane" => [[1.0, 2.0], [3.0, 5.0], [4.0, 9.0]], "row" => [3.0, 5.0])
        for formula in formulas
            component = EquationComponent(; ports=["p: signal_in", "q: signal_in"], parameters,
                variables=Dict("w" => 0.0), inputs=["u1"], definitions=Dict("a" => "p", "b" => "q"), equations=["w == ($formula)"])
            @test jacobian_error(component, [1.7, 0.6, 0.2], Float64[], 0.4; inputs=[2.0]) < 1e-7
        end
    end

    @testset "6. 표의 안쪽과 바깥" begin
        table = LookupTable([[0.0, 1.0, 3.0]], [1.0, 4.0, 2.0], :linear)
        @test table_value(table, (0.5,)) == (2.5, (3.0,))
        @test table_value(table, (4.0,)) == (1.0, (-1.0,))
        nearest = LookupTable([[0.0, 1.0, 3.0]], [1.0, 4.0, 2.0], :nearest)
        @test table_value(nearest, (4.0,)) == (2.0, (0.0,))
        @test table_value(nearest, (-1.0,)) == (1.0, (0.0,))
    end

    @testset "6-1. 계수가 일정한 식만 선형으로 본다" begin
        is_linear_equation(equation) = NuriNetwork.is_linear(EquationComponent(; ports=["p: electrical"], states=Dict("x" => 1.0),
            variables=Dict("i" => 0.0), flows=Dict("p.i" => "i"), parameters=Dict("R" => 2.0), equations=[equation, "der(x) == i"]))
        @test is_linear_equation("p.v == R * i + sin(x) * t")
        @test !is_linear_equation("p.v == x * i")
        @test !is_linear_equation("p.v == i^2")
        @test !is_linear_equation("p.v == (i > 0 ? i : 2 * i)")
    end

    @testset "6-2. 시작값: 0에서 정의되지 않는 식" begin
        # y = 1/x이고 x = 2다. x가 0에서 시작하면 첫 Newton 걸음이 정의되지 않는다.
        source = EquationComponent(; ports=["x: signal_out"], equations=["x == 2"], starts=Dict("x" => 1.0))
        reader = EquationComponent(; ports=["x: signal_in"], variables=Dict("y" => 1.0), equations=["y == 1 / x"],
            outputs=Dict("y" => "y"))
        _, outputs = solve_parts(("reader", reader, "x"), ("source", source, "x"); t_end=1.0, n_steps=1)
        @test outputs[1, end] ≈ 0.5
    end

    @testset "6-3. 한순간에 크게 바뀐 입력은 나누어 따라간다" begin
        # atan(v − u) = 0은 v와 u가 1.4 넘게 떨어진 곳에서 시작하면 Newton 걸음이 발산한다. 답은 v = u다.
        follower = EquationComponent(; ports=["p: electrical"], inputs=["u"], variables=Dict("i" => 0.0),
            flows=Dict("p.i" => "i"), equations=["i == atan(p.v - u)"], outputs=Dict("v" => "p.v"))
        connect_step(system) = (add_block!(system, "step", Step(0.5, 0.0, 10.0)); connect!(system, ("step", 1), ("net", 1)))
        t, outputs = solve_parts(("follower", follower, "a"); t_end=1.0, signals=connect_step)
        @test all(isapprox.(outputs[1, t .> 0.51], 10.0; atol=1e-9))
        @test all(isapprox.(outputs[1, t .< 0.49], 0.0; atol=1e-9))
    end

    @testset "6-4. Newton 끝내기: 반올림 크기에서 보정량이 더 줄지 않으면 멈춘다" begin
        finished = NuriNetwork.is_newton_finished
        z = [1e6, 1.0]
        @test finished(z, [5e-7, 0.0], 1.0, Inf)
        @test finished(z, [3e-6, 0.0], 1.0, 3e-6)
        @test !finished(z, [3e-6, 0.0], 1.0, 4e-6)    # 아직 줄고 있다.
        @test !finished(z, [1e-3, 0.0], 1.0, 1e-3)    # 줄지 않지만 반올림보다 크다.
        @test finished(z, [5e-7, 0.0], 0.5, Inf)      # 줄이기 전의 보정량이 반올림 크기면 걸음 비율과 관계없이 끝이다.
        @test !finished(z, [3e-6, 0.0], 0.5, 3e-6)    # 걸음을 줄인 때는 줄지 않는 보정량을 답으로 보지 않는다.
        stalled = NuriNetwork.is_newton_stalled
        @test stalled(z, [1e-2, 1e-8], 20)
        @test !stalled(z, [1e-2, 1e-8], 19)
        @test !stalled(z, [1e-2, 1e-7], 20)           # 작은 미지수도 그 크기의 √ε배 안이어야 한다.
    end

    @testset "7. 틀린 글은 이유를 알린다" begin
        base = (; ports=["p: electrical"], variables=Dict("i" => 0.0), flows=Dict("p.i" => "i"))
        message(; changes...) = try
            EquationComponent(; merge(base, (; equations=["p.v == i"]), NamedTuple(changes))...)
            ""
        catch error
            error isa ArgumentError ? error.msg : rethrow()
        end
        @test message() == ""
        @test contains(message(; equations=["p.v = i"]), "left == right")
        @test contains(message(; equations=["p.v == run(i)"]), "function run is not available")
        @test contains(message(; equations=["p.v == x"]), "unknown name x")
        @test contains(message(; equations=["p.v == i", "i == 0"]), "1 equations are needed")
        @test contains(message(; equations=["p.v == der(i)"]), "der needs")
        @test contains(message(; equations=["p.v == a"], definitions=Dict("a" => "b", "b" => "a")), "circle")
        @test contains(message(; ports=["p: electric"]), "port kind electric")
        @test contains(message(; flows=Dict("p.f" => "i")), "not a port flow")
        @test contains(message(; parameters=Dict("i" => 1.0)), "used twice")
        @test contains(message(; equations=["p.v == (i"]), "cannot read")
        @test contains(message(; equations=["p.v == lookup(g, g, i)"], parameters=Dict("g" => [1.0, 1.0])), "increasing")
    end

    @testset "9. 지수가 1보다 작은 거듭제곱의 기울기는 밑이 0일 때도 유한하다" begin
        value, slope, _ = NuriNetwork.apply_binary(:^, 0.0, 0.7)
        @test value == 0 && isfinite(slope) && slope > 0
        value, slope = NuriNetwork.apply_unary(:sqrt, 0.0)
        @test value == 0 && isfinite(slope) && slope > 0
        value, slope, _ = NuriNetwork.apply_binary(:^, 4.0, 0.5)
        @test (value, slope) == (2.0, 0.25)
    end

    @testset "10. 상태만 있는 비선형 제약식: 직교 좌표의 진자" begin
        # 같은 진자를 각도로 적은 식과 견준다. 길이 제약 x² + y² = l²를 두 번 미분해야 장력 F가 나온다.
        shared = Dict("m" => 1.0, "l" => 1.0, "d" => 0.1, "g" => 9.81)
        cartesian = EquationComponent(; ports=String[], parameters=shared, variables=Dict("F" => 0.0),
            states=Dict("x" => 1.0, "y" => 0.0, "u" => 0.0, "v" => 0.0), outputs=Dict("angle" => "atan2(x, -y)", "tension" => "F"),
            equations=["der(x) == u", "der(y) == v", "m*der(u) == -(x/l)*F - d*u", "m*der(v) == -(y/l)*F - m*g - d*v",
                "x^2 + y^2 == l^2"])
        polar = EquationComponent(; ports=String[], parameters=shared, states=Dict("theta" => pi / 2, "omega" => 0.0),
            outputs=Dict("angle" => "theta", "tension" => "m*l*omega^2 + m*g*cos(theta)"),
            equations=["der(theta) == omega", "m*l*der(omega) == -m*g*sin(theta) - l*d*omega"])
        _, outputs = solve_parts(("cartesian", cartesian), ("polar", polar); t_end=5.0, n_steps=50)
        @test maximum(abs, outputs[1, :] .- outputs[3, :]) < 1e-7
        @test maximum(abs, outputs[2, :] .- outputs[4, :]) < 1e-6
        # 일차 제약과 대수 미지수가 있는 식은 바꾸지 않는다.
        states = Dict("x" => 1.0, "y" => 2.0)
        for text in ("x == 2*y", "x^2 == F", "der(x) == y")
            node = NuriNetwork.read_expression(text)
            @test NuriNetwork.differentiate_constraints([node], states, Dict{String, Any}(), Dict{String, Any}()) == [node]
        end
    end

    @testset "8. 케이스 파일의 글로 같은 부품을 만든다" begin
        params = Dict{String, Any}("name" => "net", "type" => "physical_network", "component" => [
            Dict{String, Any}("name" => "C1", "type" => "equation_component", "nodes" => ["a", "ground"],
                "ports" => ["p: electrical", "n: electrical"], "parameters" => Dict("C" => 1e-3), "states" => Dict("vc" => 5.0),
                "definitions" => Dict("i" => "C * der(vc)"), "flows" => Dict("p.i" => "i", "n.i" => "-i"),
                "outputs" => Dict("v" => "vc"), "equations" => ["p.v - n.v == vc"]),
            Dict{String, Any}("name" => "R1", "type" => "resistor", "nodes" => ["a", "ground"], "R" => 1000.0)])
        system = BlockSystem()
        add_block!(system, "net", NuriNetwork.physical_network_from_params(params))
        result = simulate(system, accurate; t_end=1.0, n_steps=4)
        @test result.outputs["net"][1, end] ≈ 5exp(-1) rtol = 1e-8
    end
end
