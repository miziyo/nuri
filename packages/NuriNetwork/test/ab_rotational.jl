# 각도 기반 회전망의 시작 변위, 부품 방정식과 CLI를 검증한다.
using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "ab_rotational_fixtures.jl"))
using .ABRotationalFixtures: AB_ROTATIONAL_MODELS, AB_ROTATIONAL_STOP_S, AB_ROTATIONAL_STEPS,
    AB_REFERENCE_LIMITS, build_ab_a1_network, build_ab_rotational_system, ab_rotational_reference,
    ab_rotational_output_matrix, ab_rotational_relative_error

struct InvalidDisplacementLink <: Component end

NuriNetwork.port_domains(::InvalidDisplacementLink) = (MechanicalRotational, MechanicalRotationalAB)
NuriNetwork.initial_displacement_links(::InvalidDisplacementLink) = ((1, 2, 0.1),)

function simulate_ab_test(system, method_type; rtol=1e-10, atol=1e-13)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end=AB_ROTATIONAL_STOP_S, n_steps=AB_ROTATIONAL_STEPS)
end

function ab_case_text(name, blocks)
    return """
    [case]
    name = "$name"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-8
    absolute_tolerance = 1e-11
    t_end = 5.0
    n_steps = 200

    """ * blocks
end

const AB_A2_CASE_BLOCKS = """
[[block]]
name = "u1"
type = "sine_wave"
amplitude = 2.0
frequency_SI = 0.25

[[block]]
name = "u2"
type = "sine_wave"
amplitude = 0.5
frequency_SI = 0.4
phase = 1.5707963267948966

[[block]]
name = "net"
type = "physical_network"

[[block.component]]
name = "velocity_drive"
type = "angular_velocity_actuator_ab"
nodes = ["ground", "n1"]

[[block.component]]
name = "damper1"
type = "rotational_damper_ab"
nodes = ["ground", "n1"]
damping = 0.1
theta_rel = 0.0

[[block.component]]
name = "spring1"
type = "rotational_spring_ab"
nodes = ["n1", "n2"]
stiffness = 30.0

[[block.component]]
name = "initial_angle"
type = "initial_relative_angle_ab"
nodes = ["n1", "n2"]
theta_rel = 0.2

[[block.component]]
name = "inerter"
type = "rotational_inerter_ab"
nodes = ["n2", "ground"]
inertance = 0.05
w_rel = 0.0

[[block.component]]
name = "interface"
type = "rotational_interface_ab"
nodes = ["m1", "n2"]
angle_based_port = "Fab"

[[block.component]]
name = "inertia"
type = "inertia"
nodes = ["m1"]
inertia = 0.1

[[block.component]]
name = "old_damper"
type = "rotational_damper"
nodes = ["m1", "ground"]
D = 0.2

[[block.component]]
name = "spring2"
type = "rotational_spring_ab"
nodes = ["n2", "n3"]
stiffness = 15.0
theta_rel = 0.1

[[block.component]]
name = "torque"
type = "torque_sensor_ab"
nodes = ["n3", "n4"]

[[block.component]]
name = "damper2"
type = "rotational_damper_ab"
nodes = ["ground", "n4"]
damping = 0.05
theta_rel = 0.3

[[block.component]]
name = "external_velocity"
type = "external_angular_velocity_source_ab"
nodes = ["n4"]

[[block.component]]
name = "relative_motion"
type = "rotational_motion_sensor_ab"
nodes = ["n1", "n4"]
reference = "difference"

[[block.component]]
name = "absolute_motion"
type = "rotational_motion_sensor_ab"
nodes = ["n2"]
reference = "absolute"
velocity_port = false

[[connection]]
from = "u1:1"
to = "net:1"

[[connection]]
from = "u2:1"
to = "net:2"
    """

const AB_A3_CASE_BLOCKS = """
[[block]]
name = "u1"
type = "sine_wave"
amplitude = 0.3
bias = 0.4
frequency_SI = 0.2

[[block]]
name = "net"
type = "physical_network"

[[block.component]]
name = "inertia"
type = "inertia_ab"
nodes = ["n1", "n2"]
inertia = 0.5
w = 3.0

[[block.component]]
name = "torque_drive"
type = "torque_actuator_ab"
nodes = ["ground", "n1"]

[[block.component]]
name = "damper"
type = "rotational_damper_ab"
nodes = ["n1", "ground"]
damping = 0.05
theta_rel = 0.0

[[block.component]]
name = "wrapped_motion"
type = "rotational_motion_sensor_ab"
nodes = ["n1"]
reference = "absolute"
wrap_angle = true
wrap_value = -3.141592653589793

[[connection]]
from = "u1:1"
to = "net:1"
    """

@testset "057a. 각도 기반 회전망" begin
    @testset "1. 부품 매개변수와 포트 영역" begin
        @test_throws ArgumentError InertiaAB(; inertia_kg_m2=0)
        @test_throws ArgumentError RotationalSpringAB(; stiffness_N_m_rad=0)
        @test_throws ArgumentError RotationalDamperAB(; damping_N_m_s_rad=-0.1)
        @test_throws ArgumentError RotationalInerterAB(; inertance_kg_m2=0)
        @test_throws ArgumentError InertiaAB(; initial_velocity_rad_s=NaN)
        @test_throws ArgumentError RotationalSpringAB(; unloaded_relative_angle_rad=NaN)
        @test_throws ArgumentError RotationalSpringAB(; initial_relative_angle_rad=NaN)
        @test_throws ArgumentError RotationalDamperAB(; initial_relative_angle_rad=NaN)
        @test_throws ArgumentError RotationalInerterAB(; initial_relative_velocity_rad_s=NaN)
        @test_throws ArgumentError RotationalSpacerAB(; relative_angle_rad=NaN)
        @test_throws ArgumentError InitialRelativeAngleAB(; relative_angle_rad=NaN)
        @test_throws ArgumentError RotationalMotionSensorAB(; wrap_lower_rad=NaN)
        @test_throws ArgumentError RotationalMotionSensorAB(; reference=:relative)
        @test_throws ArgumentError RotationalInterfaceAB(; angle_based_port=:C)
        @test has_displacement(MechanicalRotationalAB)
        @test !has_displacement(MechanicalRotational)
        @test NuriNetwork.nominal_across(MechanicalRotationalAB) == 0.0
        network = PhysicalNetwork()
        add_component!(network, "old_inertia", Inertia(), "shaft")
        @test_throws ArgumentError add_component!(network, "ab_inertia", InertiaAB(), "shaft", "tip")
        for name in AB_ROTATIONAL_MODELS
            @test build_ab_rotational_system(name) isa BlockSystem
        end
    end

    @testset "2. 시작 변위와 출력" begin
        network = build_ab_a1_network()
        displacements = NuriNetwork.initial_node_displacements(network)
        @test displacements[1] == 0.0
        for (node, angle_rad) in (("n1", 0.25), ("n2", 0.25), ("n3", 0.55), ("n4", 0.55), ("n5", 0.65), ("n6", 0.65))
            @test displacements[network.nodes[node] + 1] ≈ angle_rad atol=1e-12 rtol=0
        end
        result = simulate_ab_test(build_ab_rotational_system("A1"), BDF)
        @test maximum(abs, ab_rotational_output_matrix(result, "A1")[:, 1] .- [1.0, 0.65, -3.0, 0.4]) <= 1e-12

        floating = PhysicalNetwork()
        add_component!(floating, "spring", RotationalSpringAB(), "ground", "n1")
        add_component!(floating, "inertia1", InertiaAB(), "n1", "n2")
        add_component!(floating, "spacer", RotationalSpacerAB(; relative_angle_rad=0.3), "n2", "n3")
        add_component!(floating, "inertia2", InertiaAB(), "n3", "n4")
        add_component!(floating, "angle", RotationalMotionSensorAB(; reference=:absolute, velocity=false), "n4")
        @test NuriNetwork.initial_node_displacements(floating) == [0.0, 0.0, 0.0, 0.3, 0.3]
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(floating))
        result = simulate(system, DormandPrince(); t_end=0.1, n_steps=1)
        @test result.outputs["net"][1, 1] == 0.3

        conflicting = PhysicalNetwork()
        add_component!(conflicting, "spacer1", RotationalSpacerAB(; relative_angle_rad=0.3), "n1", "n2")
        add_component!(conflicting, "spacer2", RotationalSpacerAB(; relative_angle_rad=0.2), "n1", "n2")
        @test_throws ArgumentError("inconsistent initial displacement link on component spacer2") NetworkBlock(conflicting)

        grounded = PhysicalNetwork()
        add_component!(grounded, "spacer", RotationalSpacerAB(; relative_angle_rad=0.1), "ground", "n1")
        add_component!(grounded, "angle", InitialRelativeAngleAB(; relative_angle_rad=0.2), "ground", "n1")
        @test_throws ArgumentError("inconsistent initial displacement link on component angle") NetworkBlock(grounded)

        invalid = PhysicalNetwork()
        add_component!(invalid, "mixed", InvalidDisplacementLink(), "ground", "n1")
        @test_throws ArgumentError NetworkBlock(invalid)
    end

    @testset "3. 부품 순서를 뒤집은 A1의 시작 출력" begin
        system = build_ab_rotational_system("A1")
        reversed = build_ab_rotational_system("A1"; reverse_order=true)
        original_result = simulate(system, DormandPrince(); t_end=0.01, n_steps=1)
        reversed_result = simulate(reversed, DormandPrince(); t_end=0.01, n_steps=1)
        expected = ab_rotational_output_matrix(original_result, "A1")[:, 1]
        observed = ab_rotational_output_matrix(reversed_result, "A1"; reverse_order=true)[:, 1]
        @test maximum(abs, observed .- expected) <= 1e-12
    end

    @testset "4. A1~A3의 독립 기준해" begin
        for name in AB_ROTATIONAL_MODELS
            reference = ab_rotational_reference(name)
            limits = getproperty(AB_REFERENCE_LIMITS, Symbol(name))
            system = build_ab_rotational_system(name)
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_ab_test(system, method_type)
                outputs = ab_rotational_output_matrix(result, name)
                @test ab_rotational_relative_error(outputs, reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "5. A2의 인터페이스 방향" begin
        base = build_ab_rotational_system("A2"; interface_port=:B)
        follower = build_ab_rotational_system("A2"; interface_port=:F)
        for method_type in (DormandPrince, BDF, NDF)
            expected = ab_rotational_output_matrix(simulate_ab_test(base, method_type), "A2")
            observed = ab_rotational_output_matrix(simulate_ab_test(follower, method_type), "A2")
            @test ab_rotational_relative_error(observed, expected) <= 1e-12
        end
    end

    @testset "6. 운동 센서의 출력 선택과 각도 감싸기" begin
        @test component_outputs(RotationalMotionSensorAB(; velocity=true, angle=true)) == 2
        @test component_outputs(RotationalMotionSensorAB(; velocity=true, angle=false)) == 1
        @test component_outputs(RotationalMotionSensorAB(; velocity=false, angle=true)) == 1
        @test component_outputs(RotationalMotionSensorAB(; velocity=false, angle=false)) == 0
        system = build_ab_rotational_system("A3"; unwrapped_sensor=true)
        result = simulate_ab_test(system, BDF)
        wrapped_rad = result.outputs["net"][2, :]
        unwrapped_rad = result.outputs["net"][3, :]
        @test maximum(abs, wrapped_rad .- (mod.(unwrapped_rad .+ π, 2π) .- π)) <= 1e-12
        @test last(unwrapped_rad) > 2π
        @test isempty(result.events)
    end

    @testset "7. CLI와 API의 일치" begin
        path = joinpath(REPO, "examples", "system", "ab_rotational.toml")
        case = load_case(path)
        expected = simulate_ab_test(build_ab_rotational_system("A1"), BDF; rtol=1e-8, atol=1e-11)
        @test run_case(case) == expected
        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $path`
        @test read(command, String) == "Case: ab_rotational (system)\n" * result_summary(case, expected) * "\n"

        mktempdir() do directory
            case_path = joinpath(directory, "ab_rotational.toml")
            expected_a2 = simulate_ab_test(build_ab_rotational_system("A2"; interface_port=:F), BDF; rtol=1e-8, atol=1e-11)
            expected_a3 = simulate_ab_test(build_ab_rotational_system("A3"), BDF; rtol=1e-8, atol=1e-11)
            write(case_path, ab_case_text("A2", AB_A2_CASE_BLOCKS))
            @test run_case(load_case(case_path)) == expected_a2
            write(case_path, ab_case_text("A3", AB_A3_CASE_BLOCKS))
            @test run_case(load_case(case_path)) == expected_a3

            for (blocks, pair) in ((AB_A3_CASE_BLOCKS, "\"absolute\"" => "\"relative\""),
                    (AB_A2_CASE_BLOCKS, "\"Fab\"" => "\"C\""),
                    (AB_A2_CASE_BLOCKS, "velocity_port = false" => "velocity_port = 0"),
                    (AB_A2_CASE_BLOCKS, "velocity_port = false" => "angle_port = 1"),
                    (AB_A3_CASE_BLOCKS, "wrap_angle = true" => "wrap_angle = \"true\""))
                write(case_path, ab_case_text("invalid_ab", replace(blocks, pair)))
                @test_throws ArgumentError run_case(load_case(case_path))
            end
        end
    end
end
