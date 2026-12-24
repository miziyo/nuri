# AB/PB 마찰과 한쪽 Hard Stop의 물리 법칙, 망 조립과 사례 설정을 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "ab_pb_friction_stop_fixtures.jl"))
using .ABPBFrictionStopFixtures

function simulate_ab_pb_friction_stop(system, method_type, t_end; rtol=1e-10, atol=1e-13, n_steps=100)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

function ab_pb_stop_case_text(name, amplitude, frequency, phase, t_end, components)
    return """
    [case]
    name = "$name"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-8
    absolute_tolerance = 1e-11
    t_end = $t_end
    n_steps = 100

    [[block]]
    name = "src"
    type = "sine_wave"
    amplitude = $amplitude
    frequency_SI = $frequency
    phase = $phase

    [[block]]
    name = "net"
    type = "physical_network"

    $components

    [[connection]]
    from = "src:1"
    to = "net:1"
    """
end

const AB_PB_F1C_COMPONENTS = """
    [[block.component]]
    name = "sensor"
    type = "translational_motion_sensor_pb"
    nodes = ["n1"]
    reference = "absolute"

    [[block.component]]
    name = "mass"
    type = "mass_with_length_friction_pb"
    nodes = ["n1", "n2"]
    mass = 1.0
    length = 0.05
    v = 0.0
    normal_force = $(50.0 - 9.81)
    breakaway_coefficient = 0.5
    breakaway_velocity = 0.1
    coulomb_coefficient = 0.4
    viscous_coefficient = 100.0

    [[block.component]]
    name = "spring"
    type = "translational_spring_pb"
    nodes = ["ground", "n1"]
    stiffness = 20.0
    rest_length = 0.0
    length = 0.0

    [[block.component]]
    name = "force"
    type = "external_force_source_pb"
    nodes = ["n1"]
    """

const AB_PB_F2_COMPONENTS = """
    [[block.component]]
    name = "sensor"
    type = "rotational_motion_sensor_ab"
    nodes = ["n1"]
    reference = "absolute"

    [[block.component]]
    name = "inertia"
    type = "inertia_with_friction_ab"
    nodes = ["n1", "n2"]
    inertia = 0.01
    w = 0.0
    normal_force = 1.0
    radius = 0.1
    breakaway_coefficient = 0.5
    breakaway_velocity = 0.1
    coulomb_coefficient = 0.4
    viscous_coefficient = 0.001

    [[block.component]]
    name = "spring"
    type = "rotational_spring_ab"
    nodes = ["ground", "n1"]
    stiffness = 0.05
    theta_rel_unloaded = 0.0
    theta_rel = 0.0

    [[block.component]]
    name = "torque"
    type = "external_torque_source_ab"
    nodes = ["n1"]
    """

const AB_PB_I1_COMPONENTS = """
    [[block.component]]
    name = "sensor"
    type = "translational_motion_sensor_pb"
    nodes = ["n1"]
    reference = "absolute"

    [[block.component]]
    name = "mass"
    type = "mass_pb"
    nodes = ["n1"]

    [[block.component]]
    name = "upper_spacer"
    type = "translational_spacer_pb"
    nodes = ["ground", "w_up"]
    length = 0.1

    [[block.component]]
    name = "upper_stop"
    type = "translational_hard_stop_pb"
    nodes = ["n1", "w_up"]
    model = "modechart"
    length = 0.1
    restitution = 0.7
    velocity_tolerance = 0.001
    force_tolerance = 0.001

    [[block.component]]
    name = "lower_spacer"
    type = "translational_spacer_pb"
    nodes = ["w_lo", "ground"]
    length = 0.1

    [[block.component]]
    name = "lower_stop"
    type = "translational_hard_stop_pb"
    nodes = ["w_lo", "n1"]
    model = "modechart"
    length = 0.1
    restitution = 0.7
    velocity_tolerance = 0.001
    force_tolerance = 0.001

    [[block.component]]
    name = "force"
    type = "external_force_source_pb"
    nodes = ["n1"]
    """

@testset "AB/PB 마찰과 한쪽 Hard Stop" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError RotationalFrictionAB(; normal_force_N=-1)
        @test_throws ArgumentError RotationalFrictionAB(; radius_m=0)
        @test_throws ArgumentError RotationalFrictionAB(; breakaway_velocity_rad_s=0)
        @test_throws ArgumentError RotationalFrictionAB(; viscous_coefficient_N_m_s_rad=-1)
        @test_throws ArgumentError TranslationalFrictionPB(; normal_force_N=-1)
        @test_throws ArgumentError TranslationalFrictionPB(; breakaway_coefficient=-1)
        @test_throws ArgumentError TranslationalFrictionPB(; coulomb_coefficient=-1)
        @test_throws ArgumentError TranslationalFrictionPB(; coulomb_coefficient=0.9)
        @test_throws ArgumentError TranslationalFrictionPB(; breakaway_velocity_m_s=0)
        @test_throws ArgumentError TranslationalFrictionPB(; viscous_coefficient_N_s_m=-1)
        @test_throws ArgumentError TranslationalFrictionPB(; normal_force_N=NaN)
        @test_throws ArgumentError InertiaWithFrictionAB(; inertia_kg_m2=0)
        @test_throws ArgumentError InertiaWithFrictionAB(; initial_velocity_rad_s=Inf)
        @test_throws ArgumentError MassWithFrictionPB(; mass_kg=0)
        @test_throws ArgumentError MassWithFrictionPB(; external_normal_force_N=-1)
        @test_throws ArgumentError MassWithLengthFrictionPB(; mass_kg=0)
        @test_throws ArgumentError MassWithLengthFrictionPB(; length_m=-1)
        @test_throws ArgumentError RotationalHardStopAB(; stiffness_N_m_rad=-1)
        @test_throws ArgumentError RotationalHardStopAB(; damping_N_m_s_rad=-1)
        @test_throws ArgumentError RotationalHardStopAB(; transition_rad=0)
        @test_throws ArgumentError RotationalHardStopAB(; velocity_tolerance_rad_s=-1)
        @test_throws ArgumentError RotationalHardStopAB(; torque_tolerance_N_m=-1)
        @test_throws ArgumentError TranslationalHardStopPB(; stiffness_N_m=-1)
        @test_throws ArgumentError TranslationalHardStopPB(; damping_N_s_m=-1)
        @test_throws ArgumentError TranslationalHardStopPB(; transition_m=0)
        @test_throws ArgumentError TranslationalHardStopPB(; restitution=1.1)
        @test_throws ArgumentError TranslationalHardStopPB(; restitution=-0.1)
        @test_throws ArgumentError TranslationalHardStopPB(; velocity_tolerance_m_s=-1)
        @test_throws ArgumentError TranslationalHardStopPB(; force_tolerance_N=-1)
        @test_throws ArgumentError TranslationalHardStopPB(; model=:spring)
        @test_throws ArgumentError TranslationalHardStopPB(; initial_length_m=NaN)
        @test RotationalFrictionAB(; normal_force_N=0) isa RotationalFrictionAB
        @test TranslationalFrictionPB(; breakaway_coefficient=0, coulomb_coefficient=0) isa TranslationalFrictionPB
    end

    @testset "2. 법선력과 경사 항" begin
        domain_cases = (
            (nothing, 9.81, 0.0, -2.4525),
            (MechanicalTranslationalPropertiesPB(; gravity_m_s2=3.7), 3.7, 0.0, -0.925),
            (MechanicalTranslationalPropertiesPB(; incline_rad=π / 3),
                9.81 * abs(cos(π / 3)), 9.81 * sin(π / 3), -9.721959),
        )
        for (properties, expected_normal_N, expected_gravity_N, expected_acceleration_m_s2) in domain_cases
            network = PhysicalNetwork()
            add_component!(network, "mass", MassWithFrictionPB(; initial_velocity_m_s=1), "n1")
            add_component!(network, "damper", TranslationalDamperPB(; damping_N_s_m=0), "ground", "n1")
            add_component!(network, "sensor", TranslationalMotionSensorPB(; reference=:absolute), "n1")
            if properties !== nothing
                add_component!(network, "properties", properties, "n1")
            end

            mass = first(NuriNetwork.resolve_domain_parameters(network))
            @test abs(mass.normal_force_N - expected_normal_N) <= 1e-14
            @test abs(mass.gravity_force_N - expected_gravity_N) <= 1e-14
            system = BlockSystem()
            add_block!(system, "net", NetworkBlock(network))
            dt = 1e-3
            result = simulate_ab_pb_friction_stop(system, BDF, dt; n_steps=1)
            acceleration_m_s2 = (result.outputs["net"][1, end] - 1) / dt
            @test abs(acceleration_m_s2 - expected_acceleration_m_s2) <= 1e-6
        end
    end

    @testset "3. 결합 부품과 별도 마찰 부품의 등가" begin
        properties = MechanicalTranslationalPropertiesPB(; incline_rad=π / 6)
        pairs = (
            (build_ab_pb_friction_stop_system("F1"), build_ab_pb_friction_stop_system("F1b")),
            (build_ab_pb_friction_stop_system("F1"), build_ab_pb_friction_stop_system("F1c")),
            (build_ab_pb_friction_stop_system("F1b"), build_ab_pb_friction_stop_system("F1c")),
            (build_ab_pb_friction_stop_system("F2"), build_ab_pb_friction_stop_system("F2b")),
            (build_ab_pb_friction_stop_system("F1"; properties, external_normal_force_N=2),
                build_ab_pb_friction_stop_system("F1b"; properties, external_normal_force_N=2)),
        )
        for (combined, separate) in pairs
            for method_type in (DormandPrince, BDF, NDF)
                output = simulate_ab_pb_friction_stop(combined, method_type, 4.0).outputs["net"]
                reference = simulate_ab_pb_friction_stop(separate, method_type, 4.0).outputs["net"]
                @test ab_pb_friction_stop_relative_error(output, reference) <= 2e-8
            end
        end
    end

    @testset "4. 초기 간격, 접촉 부호와 정적 평형" begin
        for (stop, expected_gap_m) in ((TranslationalHardStopPB(; initial_length_m=0.1), 0.1),
                (TranslationalHardStopPB(; initial_length_m=nothing), 0.0))
            network = PhysicalNetwork()
            add_component!(network, "mass", MassPB(), "n1")
            add_component!(network, "stop", stop, "ground", "n1")
            @test last(NetworkBlock(network).initial) == expected_gap_m
        end

        invalid_network = PhysicalNetwork()
        add_component!(invalid_network, "mass", MassPB(), "n1")
        add_component!(invalid_network, "stop", TranslationalHardStopPB(; model=:impact), "ground", "n1")
        @test_throws ArgumentError NetworkBlock(invalid_network)

        network = PhysicalNetwork()
        add_component!(network, "mass", MassPB(), "n1")
        stop = TranslationalHardStopPB(; model=:full_damped, stiffness_N_m=1e4, damping_N_s_m=200, initial_length_m=0.05)
        add_component!(network, "stop", stop, "ground", "n1")
        add_component!(network, "properties", MechanicalTranslationalPropertiesPB(; incline_rad=π / 2), "n1")
        add_component!(network, "sensor", TranslationalMotionSensorPB(; reference=:absolute), "n1")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        output = simulate_ab_pb_friction_stop(system, BDF, 5.0).outputs["net"]
        @test abs(output[2, end] - (-9.81e-4)) <= 1e-9
        @test abs(output[1, end]) <= 1e-9

        network = PhysicalNetwork()
        add_component!(network, "inertia", InertiaAB(), "n1", "n2")
        stop = RotationalHardStopAB(; model=:full_damped, stiffness_N_m_rad=100, damping_N_m_s_rad=2, initial_angle_rad=0.05)
        add_component!(network, "stop", stop, "ground", "n1")
        add_component!(network, "torque", ExternalTorqueSourceAB(), "n1")
        add_component!(network, "sensor", RotationalMotionSensorAB(; reference=:absolute), "n1")
        system = BlockSystem()
        add_block!(system, "src", Constant(-0.5))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("src", 1), ("net", 1))
        output = simulate_ab_pb_friction_stop(system, BDF, 5.0).outputs["net"]
        @test abs(output[2, end] - (-0.005)) <= 1e-9
        @test abs(output[1, end]) <= 1e-9
    end

    @testset "5. 독립 기준해와 사건 수" begin
        for (name, reference_limits, _, expected_events) in AB_PB_FRICTION_STOP_CASES
            system = build_ab_pb_friction_stop_system(name)
            reference = ab_pb_friction_stop_reference(name)
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_ab_pb_friction_stop(system, method_type, ab_pb_friction_stop_end_s(name))
                @test ab_pb_friction_stop_relative_error(result.outputs["net"], reference) <= reference_limits[i][3]
                @test length(result.events) == expected_events
            end
        end
    end

    @testset "7. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "ab_pb_friction_stop.toml")
        expected = simulate_ab_pb_friction_stop(build_ab_pb_friction_stop_system("H3"), BDF, 4.0; rtol=1e-8, atol=1e-11)
        @test run_case(load_case(example_path)) == expected

        mktempdir() do directory
            case_path = joinpath(directory, "friction_stop.toml")
            cases = (
                ("F1c", 30.0, 0.5, 0.0, AB_PB_F1C_COMPONENTS),
                ("F2", 0.06, 0.5, 0.0, AB_PB_F2_COMPONENTS),
                ("I1", 2.0, 1 / 16, Float64(π / 2), AB_PB_I1_COMPONENTS),
            )
            for (name, amplitude, frequency, phase, components) in cases
                t_end = ab_pb_friction_stop_end_s(name)
                write(case_path, ab_pb_stop_case_text(name, amplitude, frequency, phase, t_end, components))
                expected = simulate_ab_pb_friction_stop(build_ab_pb_friction_stop_system(name), BDF, t_end; rtol=1e-8, atol=1e-11)
                @test run_case(load_case(case_path)) == expected
            end

            invalid_friction = replace(AB_PB_F1C_COMPONENTS, "coulomb_coefficient = 0.4" => "coulomb_coefficient = 0.9")
            write(case_path, ab_pb_stop_case_text("invalid_friction", 30.0, 0.5, 0.0, 4.0, invalid_friction))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_stop = replace(AB_PB_I1_COMPONENTS, "model = \"modechart\"" => "model = \"spring\"")
            write(case_path, ab_pb_stop_case_text("invalid_stop", 2.0, 1 / 16, Float64(π / 2), 6.0, invalid_stop))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end

    @testset "8. 신호로 받는 법선력" begin
        @test_throws ArgumentError TranslationalFrictionPB(; normal_force_spec="other")
        pairs = ((TranslationalFrictionPB(; normal_force_spec="variable"), force -> TranslationalFrictionPB(; normal_force_N=force)),
            (RotationalFrictionAB(; normal_force_spec="variable"), force -> RotationalFrictionAB(; normal_force_N=force)))
        for (variable, constant) in pairs
            @test component_inputs(variable) == 1
            @test component_inputs(constant(3.0)) == 0
            # 입력 F의 결과는 매개변수로 F를 준 결과와 같다. 음수 입력은 0으로 본다.
            for (force, parameter) in ((25.0, 25.0), (-4.0, 0.0)), velocity in (-0.3, 1e-4, 2.0)
                results = map(((variable, [force]), (constant(parameter), Float64[]))) do (component, u)
                    view = LocalView([1, 2], 3:2, 1:0, eachindex(u), 1:0, 1:0)
                    residual = zeros(2)
                    jacobian = zeros(2, 2)
                    evaluate!(residual, jacobian, component, view, NetworkPoint([0.0, velocity], Float64[], u, 0.0), nothing)
                    (residual, jacobian)
                end
                @test results[1] == results[2]
            end
        end
    end
end
