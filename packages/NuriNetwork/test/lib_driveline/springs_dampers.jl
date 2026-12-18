# 작업 200: Driveline 스프링·감쇠기의 포트, 상태, 매개변수 검사와 표 함수를 검증한다.

@testset "200 Driveline 스프링·감쇠기" begin
    @testset "1. 표 함수" begin
        curve = TabulatedCurve([0.0, 1.0, 3.0], [0.0, 2.0, 3.0])
        # 구간 안: f(0.5) = 1, 기울기 2. 둘째 구간: f(2) = 2.5, 기울기 0.5.
        @test curve_value_slope(curve, 0.5) == (1.0, 2.0)
        @test curve_value_slope(curve, 2.0) == (2.5, 0.5)
        # 선형 외삽: f(−1) = −2, f(5) = 4.
        @test curve_value(curve, -1.0) == -2.0
        @test curve_value(curve, 5.0) == 4.0
        nearest = TabulatedCurve([0.0, 1.0, 3.0], [0.0, 2.0, 3.0]; extrapolation=:nearest)
        @test curve_value_slope(nearest, -1.0) == (0.0, 0.0)
        @test curve_value_slope(nearest, 5.0) == (3.0, 0.0)
        @test_throws ArgumentError TabulatedCurve([0.0], [1.0])
        @test_throws ArgumentError TabulatedCurve([0.0, 0.0], [1.0, 2.0])
        @test_throws ArgumentError TabulatedCurve([0.0, 1.0], [1.0])
        @test_throws ArgumentError TabulatedCurve([0.0, NaN], [1.0, 2.0])
        @test_throws ArgumentError TabulatedCurve([0.0, 1.0], [1.0, 2.0]; extrapolation=:clip)
        # 다항식: x ≥ 0은 Σ pᵢ xⁱ, x < 0은 −Σ nᵢ |x|ⁱ. 회전 스프링 기본 압축 계수로 f(−1) = −(10 − 0.1 + 1).
        twosided = PolynomialCurve([1.0, 0.0, 0.1, 0.0, 0.01], [10.0, -0.1, 1.0, 0.0, 0.0])
        @test curve_value(twosided, 1.0) ≈ 1.11
        @test curve_value(twosided, -1.0) ≈ -10.9
        @test curve_value_slope(twosided, 2.0)[2] ≈ 1 + 3 * 0.1 * 4 + 5 * 0.01 * 16
        @test curve_value_slope(twosided, -2.0)[2] ≈ 10 - 2 * 0.1 * 2 + 3 * 4
        symmetric = nonlinear_characteristic(:polynomial, [2.0, 0.0, 1.0], nothing, [], [], :linear)
        @test curve_value(symmetric, -0.5) ≈ -curve_value(symmetric, 0.5)
        # 표에 원점이 없으면 (0, 0)을 넣는다.
        table = nonlinear_characteristic(:table, nothing, nothing, [-1.0, 1.0], [-2.0, 4.0], :linear)
        @test curve_value(table, 0.0) == 0.0
        @test curve_value(table, 0.5) ≈ 2.0
        @test_throws ArgumentError nonlinear_characteristic(:spline, [1.0], nothing, [], [], :linear)
        @test_throws ArgumentError PolynomialCurve([1.0, NaN], [1.0])
    end

    @testset "2. 포트, 상태, 입력" begin
        rotational = (MechanicalRotational, MechanicalRotational)
        translational = (MechanicalTranslational, MechanicalTranslational)
        # 부품, 포트 분야, 상태 수, 입력 수, 감시 함수 수, 선형 여부.
        components = (
            (NonlinearRotationalSpring(), rotational, 1, 0, 0, true),
            (NonlinearTranslationalSpring(), translational, 1, 0, 0, true),
            (NonlinearRotationalDamper(), rotational, 0, 0, 0, false),
            (NonlinearTranslationalDamper(), translational, 0, 0, 0, false),
            (VariableRotationalSpring(), rotational, 1, 1, 0, true),
            (VariableTranslationalSpring(), translational, 1, 1, 0, true),
            (VariableRotationalDamper(), rotational, 0, 1, 0, false),
            (VariableTranslationalDamper(), translational, 0, 1, 0, false),
        )
        for (component, domains, states, inputs, guards, linear) in components
            @test port_domains(component) == domains
            @test component_states(component) == states
            @test component_inputs(component) == inputs
            @test component_guards(component) == guards
            @test is_linear(component) == linear
        end
        @test initial_states(NonlinearRotationalSpring(; initial_deformation_rad=0.2)) == [0.2]
        @test initial_states(VariableTranslationalSpring(; initial_deformation_m=-0.1)) == [-0.1]
    end

    @testset "3. 비틀림 스프링-감쇠기 구성" begin
        # 기본: 스프링 + 감쇠기. 쿨롱 토크 > 0이면 감쇠기 대신 마찰, 하드 스톱을 켜면 하나 더.
        default_parts = composite_parts(TorsionalSpringDamper())
        @test [part[1] for part in default_parts] == ["spring", "damper"]
        rotational = (MechanicalRotational, MechanicalRotational)
        @test composite_port_domains(TorsionalSpringDamper()) == rotational
        friction_parts = composite_parts(TorsionalSpringDamper(; coulomb_torque_N_m=2, hard_stop=true))
        @test [part[1] for part in friction_parts] == ["spring", "friction", "hard_stop"]
        @test [part[1] for part in composite_parts(TorsionalSpringDamper(; stiffness_N_m_rad=0))] == ["damper"]
        @test initial_states(default_parts[1][2]) == [0.0]
        friction = ConstantFriction{MechanicalRotational}(; kinetic_limit=2.0, static_ratio=1.5, viscous=0.1)
        @test port_domains(friction) == rotational
        @test NuriNetwork.torque_limits(friction, nothing, nothing) == (2.0, 3.0, -3.0)
        @test_throws ArgumentError TorsionalSpringDamper(; static_kinetic_ratio=1)
        @test_throws ArgumentError TorsionalSpringDamper(; coulomb_torque_N_m=-1)
        @test_throws ArgumentError ConstantFriction{MechanicalRotational}(; kinetic_limit=0)
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError NonlinearRotationalSpring(; parameterization=:table, deformation_rad=[0.0, 1.0], torque_N_m=[0.0])
        @test_throws ArgumentError NonlinearTranslationalDamper(; parameterization=:table, velocity_m_s=[1.0, 0.0], force_N=[0.0, 1.0])
        @test_throws ArgumentError VariableRotationalSpring(; minimum_stiffness_N_m_rad=-1)
        @test_throws ArgumentError VariableTranslationalSpring(; initial_deformation_m=Inf)
        @test_throws ArgumentError VariableRotationalDamper(; minimum_damping_N_m_s_rad=-1)
        @test_throws ArgumentError VariableTranslationalDamper(; minimum_damping_N_s_m=NaN)
        @test_throws ArgumentError TorsionalSpringDamper(; stiffness_N_m_rad=-1)
        @test_throws ArgumentError TorsionalSpringDamper(; damping_N_m_s_rad=-1)
        @test_throws ArgumentError TorsionalSpringDamper(; hard_stop=true, upper_bound_rad=-0.1, lower_bound_rad=0.1)
    end

    @testset "5. 일정한 입력의 가변 감쇠기는 선형 감쇠기와 같다" begin
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        results = Matrix{Float64}[]
        for variable in (true, false)
            network = PhysicalNetwork()
            add_component!(network, "sensor", RotationalMotionSensor(), "a", "ground")
            add_component!(network, "body", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=2.0), "a")
            add_component!(network, "spring", RotationalSpring(; stiffness_N_m_rad=1.0), "a", "ground")
            system = BlockSystem()
            if variable
                add_component!(network, "damper", VariableRotationalDamper(), "a", "ground")
                add_block!(system, "damping", Constant(0.02))
            else
                add_component!(network, "damper", RotationalDamper(; damping_N_m_s_rad=0.02), "a", "ground")
            end
            add_block!(system, "net", NetworkBlock(network))
            if variable
                connect!(system, ("damping", 1), ("net", 1))
            end
            push!(results, simulate(system, method; t_end=1.0, n_steps=50).outputs["net"])
        end
        @test maximum(abs, results[1] .- results[2]) <= 1e-9
    end
end
