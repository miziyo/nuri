# 기계 부품의 포트, 초기 상태, 회로 해석과 케이스 파일을 검증한다.

function mechanical_test_system(network, source_value)
    system = BlockSystem()
    add_block!(system, "force", Constant(source_value))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("force", 1), ("net", 1))
    return system
end

@testset "020 기계 부품" begin
    @testset "1. 포트, 상태, 입출력, 처음 값" begin
        translational = (MechanicalTranslational, MechanicalTranslational)
        rotational = (MechanicalRotational, MechanicalRotational)
        no_states = Float64[]
        # 부품, 포트 분야, 내부 미지수 수, 입력 수, 출력 수, 초기 상태.
        components = (
            (Mass(), (MechanicalTranslational,), 1, 0, 0, [0.0]),
            (Inertia(), (MechanicalRotational,), 1, 0, 0, [0.0]),
            (TranslationalSpring(), translational, 0, 0, 0, [0.0]),
            (RotationalSpring(), rotational, 0, 0, 0, [0.0]),
            (TranslationalDamper(), translational, 0, 0, 0, no_states),
            (RotationalDamper(), rotational, 0, 0, 0, no_states),
            (TranslationalInerter(), translational, 1, 0, 0, [0.0]),
            (RotationalInerter(), rotational, 1, 0, 0, [0.0]),
            (ControlledForceSource(), translational, 0, 1, 0, no_states),
            (ControlledTorqueSource(), rotational, 0, 1, 0, no_states),
            (ControlledVelocitySource(), translational, 1, 1, 0, no_states),
            (ControlledAngularVelocitySource(), rotational, 1, 1, 0, no_states),
            (TranslationalMotionSensor(), translational, 0, 0, 2, [0.0]),
            (RotationalMotionSensor(), rotational, 0, 0, 2, [0.0]),
            (ForceSensor(), translational, 1, 0, 1, no_states),
            (TorqueSensor(), rotational, 1, 0, 1, no_states),
        )
        for (component, domains, internals, inputs, outputs, initial) in components
            @testset "$(nameof(typeof(component)))" begin
                @test port_domains(component) == domains
                @test component_states(component) == length(initial)
                @test component_internals(component) == internals
                @test component_inputs(component) == inputs
                @test component_outputs(component) == outputs
                @test initial_states(component) == initial
            end
        end
        @test initial_states(Mass(; initial_velocity_m_s=-1.25)) == [-1.25]
        @test initial_states(Inertia(; initial_velocity_rad_s=1.25)) == [1.25]
        @test initial_states(TranslationalSpring(; initial_deformation_m=-0.25)) == [-0.25]
        @test initial_states(RotationalSpring(; initial_deformation_rad=0.25)) == [0.25]
        @test initial_states(TranslationalInerter(; initial_velocity_m_s=2.0)) == [2.0]
        @test initial_states(RotationalInerter(; initial_velocity_rad_s=-2.0)) == [-2.0]
        @test initial_states(TranslationalMotionSensor(; initial_position_m=3.0)) == [3.0]
        @test initial_states(RotationalMotionSensor(; initial_angle_rad=8.0)) == [8.0]
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError Mass(; mass_kg=0)
        @test_throws ArgumentError TranslationalSpring(; stiffness_N_m=-1)
        @test_throws ArgumentError TranslationalDamper(; damping_N_s_m=-0.1)
        @test_throws ArgumentError TranslationalInerter(; inertance_kg=0)
        @test_throws ArgumentError Inertia(; inertia_kg_m2=NaN)
        @test_throws ArgumentError RotationalSpring(; stiffness_N_m_rad=Inf)
        @test_throws ArgumentError RotationalDamper(; damping_N_m_s_rad=NaN)
        @test_throws ArgumentError RotationalInerter(; inertance_kg_m2=-1)
        @test_throws ArgumentError Mass(; initial_velocity_m_s=Inf)
        @test_throws ArgumentError TranslationalMotionSensor(; initial_position_m=NaN)
        @test_throws ArgumentError RotationalMotionSensor(; initial_angle_rad=-Inf)
        @test TranslationalDamper(; damping_N_s_m=0).damping_N_s_m == 0
        @test RotationalDamper(; damping_N_m_s_rad=0).damping_N_m_s_rad == 0
    end

    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)

    @testset "3. M1 일정한 힘에 의한 운동" begin
        network = PhysicalNetwork()
        add_component!(network, "sensor", TranslationalMotionSensor(), "m", "ground")
        add_component!(network, "mass", Mass(), "m")
        add_component!(network, "source", ControlledForceSource(), "m", "ground")
        system = mechanical_test_system(network, 1.0)
        outputs = simulate(system, method; t_end=1.0, n_steps=100).outputs["net"]
        # F/m = 1 m/s², v = t, x = t²/2.
        @test abs(outputs[1, end] - 1.0) <= 1e-9
        @test abs(outputs[2, end] - 0.5) <= 1e-9
    end

    @testset "4. 서로 다른 분야를 한 절점에 연결" begin
        network = PhysicalNetwork()
        add_component!(network, "resistor", Resistor(), "mixed", "ground")
        @test_throws ArgumentError(
            "mass port 1 is $MechanicalTranslational, node mixed is $Electrical") add_component!(
            network, "mass", Mass(), "mixed")
    end

    @testset "5. M2 케이스 파일과 API의 결과 일치" begin
        network = PhysicalNetwork()
        add_component!(network, "sensor", TranslationalMotionSensor(), "m", "ground")
        add_component!(network, "mass", Mass(; mass_kg=2), "m")
        add_component!(network, "fs", ForceSensor(), "m", "fc")
        add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=800), "fc", "ground")
        add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=8), "m", "ground")
        add_component!(network, "source", ControlledForceSource(), "m", "ground")
        system = mechanical_test_system(network, 10.0)
        api_result = simulate(system, method; t_end=1.0, n_steps=100)

        case_path = joinpath(REPO, "examples", "system", "mass_spring_damper.toml")
        case = load_case(case_path)
        case_result = run_case(case)
        @test case_result.t == api_result.t
        @test case_result.names == api_result.names
        @test case_result.outputs == api_result.outputs
        @test case_result.events == api_result.events

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $case_path`
        expected = "Case: mass_spring_damper (system)\n" * result_summary(case, api_result) * "\n"
        @test read(command, String) == expected
    end

    @testset "6. 입력이 만드는 종속 상태" begin
        network = PhysicalNetwork()
        add_component!(network, "mass", Mass(), "m")
        add_component!(network, "source", ControlledVelocitySource(), "m", "ground")
        system = mechanical_test_system(network, 0.5)
        @test_throws ArgumentError("dependent states driven by inputs are not supported (input derivatives are unknown); " *
            "set input_filter on the component that receives the signal (for example 1e-3 s)") simulate(
            system, method; t_end=1.0, n_steps=100)
    end
end
