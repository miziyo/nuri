# 위치 기반 병진망의 시작 변위, 중력 전파와 CLI를 검증한다.
using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "pb_translational_fixtures.jl"))
using .PBTranslationalFixtures: PB_MODELS, PB_STOP_S, PB_STEPS, PB_REFERENCE_LIMITS,
    build_pb_network, build_pb_system, pb_translational_reference,
    pb_translational_output_matrix, pb_translational_relative_error

function simulate_pb_test(system, method_type; rtol=1e-10, atol=1e-13, t_end=PB_STOP_S, n_steps=PB_STEPS)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

function pb_free_fall_system()
    network = PhysicalNetwork()
    add_component!(network, "mass1", MassPB(; mass_kg=0.3), "n1")
    add_component!(network, "spacer", TranslationalSpacerPB(; length_m=0.1), "n1", "n2")
    add_component!(network, "mass2", MassWithLengthPB(; mass_kg=0.2, length_m=0.05), "n2", "n3")
    add_component!(network, "properties", MechanicalTranslationalPropertiesPB(; gravity_m_s2=9.81, incline_rad=0.4), "n3")
    add_component!(network, "motion", TranslationalMotionSensorPB(; reference=:absolute), "n1")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function pb_case_text(name, blocks)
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

const PB_P2_CASE_BLOCKS = """
[[block]]
name = "u1"
type = "sine_wave"
amplitude = 0.4
frequency_SI = 0.25

[[block]]
name = "u2"
type = "sine_wave"
amplitude = 0.1
frequency_SI = 0.4
phase = 1.5707963267948966

[[block]]
name = "net"
type = "physical_network"
component = [
    {name = "velocity_drive", type = "translational_velocity_actuator_pb", nodes = ["ground", "n1"]},
    {name = "damper1", type = "translational_damper_pb", nodes = ["ground", "n1"], damping = 0.1, length = 0.0},
    {name = "spring1", type = "translational_spring_pb", nodes = ["n1", "n2"], stiffness = 300.0, rest_length = 0.0},
    {name = "initial_length", type = "initial_length_pb", nodes = ["n1", "n2"], length = 0.15},
    {name = "mass", type = "mass_pb", nodes = ["n2"], mass = 0.2},
    {name = "interface", type = "translational_interface_pb", nodes = ["m1", "n2"], position_based_port = "Fpb"},
    {name = "old_mass", type = "mass", nodes = ["m1"], mass = 0.1},
    {name = "old_damper", type = "translational_damper", nodes = ["m1", "ground"], D = 2.0},
    {name = "spring2", type = "translational_spring_pb", nodes = ["n2", "n3"], stiffness = 150.0, rest_length = 0.05, length = 0.1},
    {name = "force", type = "force_sensor_pb", nodes = ["n3", "n4"]},
    {name = "damper2", type = "translational_damper_pb", nodes = ["ground", "n4"], damping = 0.5, length = 0.25},
    {name = "external_velocity", type = "external_translational_velocity_source_pb", nodes = ["n4"]},
    {name = "relative_motion", type = "translational_motion_sensor_pb", nodes = ["n1", "n4"], reference = "difference"},
    {name = "absolute_motion", type = "translational_motion_sensor_pb", nodes = ["n2"], reference = "absolute", velocity_port = false},
]

[[connection]]
from = "u1:1"
to = "net:1"

[[connection]]
from = "u2:1"
to = "net:2"
    """

const PB_P3_CASE_BLOCKS = """
[[block]]
name = "u1"
type = "sine_wave"
amplitude = 0.5
frequency_SI = 0.5

[[block]]
name = "net"
type = "physical_network"
component = [
    {name = "spring1", type = "translational_spring_pb", nodes = ["ground", "n1"], stiffness = 100.0, rest_length = 0.0, length = 0.1},
    {name = "mass1", type = "mass_pb", nodes = ["n1"], mass = 1.0},
    {name = "properties", type = "mechanical_translational_properties_pb", nodes = ["n1"], gravity = 3.7, beta = 0.3490658503988659},
    {name = "spring3", type = "translational_spring_pb", nodes = ["ground", "n3"], stiffness = 50.0, rest_length = 0.0, length = 0.2},
    {name = "mass3", type = "mass_pb", nodes = ["n3"], mass = 0.5},
    {name = "mass2", type = "mass_pb", nodes = ["n2"], mass = 0.4},
    {name = "interface1", type = "translational_interface_pb", nodes = ["n1", "m1"], position_based_port = "Bpb"},
    {name = "old_spring", type = "translational_spring", nodes = ["m1", "m2"], spr_rate = 80.0},
    {name = "old_damper", type = "translational_damper", nodes = ["m1", "m2"], D = 0.5},
    {name = "interface2", type = "translational_interface_pb", nodes = ["n2", "m2"], position_based_port = "Bpb"},
    {name = "external_force", type = "external_force_source_pb", nodes = ["n2"]},
    {name = "motion1", type = "translational_motion_sensor_pb", nodes = ["n1"], reference = "absolute", velocity_port = false},
    {name = "motion3", type = "translational_motion_sensor_pb", nodes = ["n3"], reference = "absolute", velocity_port = false},
    {name = "motion2", type = "translational_motion_sensor_pb", nodes = ["n2"], reference = "absolute", position_port = false},
]

[[connection]]
from = "u1:1"
to = "net:1"
    """

@testset "057b. 위치 기반 병진망" begin
    @testset "1. 부품 매개변수와 포트 영역" begin
        @test_throws ArgumentError MassPB(; mass_kg=0)
        @test_throws ArgumentError MassWithLengthPB(; mass_kg=-1)
        @test_throws ArgumentError MassWithLengthPB(; length_m=-0.1)
        @test_throws ArgumentError TranslationalSpringPB(; stiffness_N_m=0)
        @test_throws ArgumentError TranslationalDamperPB(; damping_N_s_m=-1)
        @test_throws ArgumentError MechanicalTranslationalPropertiesPB(; gravity_m_s2=-1)
        @test_throws ArgumentError MassPB(; mass_kg=NaN)
        @test_throws ArgumentError MassPB(; initial_velocity_m_s=NaN)
        @test_throws ArgumentError MassWithLengthPB(; mass_kg=NaN)
        @test_throws ArgumentError MassWithLengthPB(; length_m=NaN)
        @test_throws ArgumentError MassWithLengthPB(; initial_velocity_m_s=NaN)
        @test_throws ArgumentError TranslationalSpringPB(; stiffness_N_m=NaN)
        @test_throws ArgumentError TranslationalSpringPB(; rest_length_m=NaN)
        @test_throws ArgumentError TranslationalSpringPB(; initial_length_m=NaN)
        @test_throws ArgumentError TranslationalDamperPB(; damping_N_s_m=NaN)
        @test_throws ArgumentError TranslationalDamperPB(; initial_length_m=NaN)
        @test_throws ArgumentError TranslationalSpacerPB(; length_m=NaN)
        @test_throws ArgumentError InitialLengthPB(; length_m=NaN)
        @test_throws ArgumentError MechanicalTranslationalPropertiesPB(; gravity_m_s2=NaN)
        @test_throws ArgumentError MechanicalTranslationalPropertiesPB(; incline_rad=NaN)
        @test_throws ArgumentError TranslationalMotionSensorPB(; reference=:relative)
        @test_throws ArgumentError TranslationalInterfacePB(; position_based_port=:C)
        @test has_displacement(MechanicalTranslationalPB)
        @test has_domain_parameters(MechanicalTranslationalPB)
        @test !has_domain_parameters(MechanicalTranslational)
        @test NuriNetwork.nominal_across(MechanicalTranslationalPB) == 0.0
        @test default_domain_parameters(MechanicalTranslationalPB) == (gravity_m_s2=9.81, incline_rad=0.0)

        network = PhysicalNetwork()
        add_component!(network, "old_mass", Mass(), "old")
        @test_throws ArgumentError add_component!(network, "pb_mass", MassPB(), "old")
        for name in PB_MODELS
            @test build_pb_system(name) isa BlockSystem
        end
    end

    @testset "2. 시작 변위와 출력" begin
        expected = [0.5, 0.4, 2.0, 0.28]
        for reverse_order in (false, true)
            network = build_pb_network("P1"; reverse_order)
            displacements = NuriNetwork.initial_node_displacements(network)
            @test displacements[1] == 0.0
            for (node, position_m) in (("n1", 0.12), ("n2", 0.32), ("n3", 0.32), ("n4", 0.4))
                @test displacements[network.nodes[node] + 1] ≈ position_m atol=1e-12 rtol=0
            end
            result = simulate_pb_test(build_pb_system("P1"; reverse_order), BDF)
            outputs = pb_translational_output_matrix(result, "P1"; reverse_order)
            @test maximum(abs, outputs[:, 1] .- expected) <= 1e-12
        end
    end

    @testset "3. 영역 매개변수 전파와 자유 낙하" begin
        network = build_pb_network("P1")
        original = deepcopy(network)
        components = NuriNetwork.resolve_domain_parameters(network)
        @test components !== network.components
        @test components isa Vector{Component}
        @test network.components == original.components
        block = NetworkBlock(network)
        @test block.components == components
        @test network.components == original.components
        @test network.nodes == original.nodes
        @test network.node_domains == original.node_domains
        @test network.connections == original.connections
        @test network.names == original.names
        @test network.name_set == original.name_set
        mass_forces_N = [part.gravity_force_N for part in components if part isa Union{MassPB, MassWithLengthPB}]
        @test maximum(abs, mass_forces_N .- [0.5 * 9.81 * 0.5, 0.3 * 9.81 * 0.5]) <= 1e-15
        @test all(part -> iszero(part.gravity_force_N), filter(part -> part isa Union{MassPB, MassWithLengthPB}, network.components))

        duplicate = MechanicalTranslationalPropertiesPB(; gravity_m_s2=9.81, incline_rad=0.5235987755982988)
        add_component!(network, "duplicate", duplicate, "n1")
        @test_throws ArgumentError("domain parameter sources properties and duplicate share a connected group") NetworkBlock(network)

        separated = build_pb_network("P3")
        components = NuriNetwork.resolve_domain_parameters(separated)
        mass_forces_N = [part.gravity_force_N for part in components if part isa MassPB]
        expected_N = [3.7 * sin(π / 9), 0.5 * 3.7 * sin(π / 9), 0.0]
        @test maximum(abs, mass_forces_N .- expected_N) <= 1e-15
        add_component!(separated, "properties2", MechanicalTranslationalPropertiesPB(; gravity_m_s2=2, incline_rad=0.4), "n2")
        @test NetworkBlock(separated) isa NetworkBlock

        free_fall = pb_free_fall_system()
        acceleration_m_s2 = -9.81 * sin(0.4)
        for method_type in (DormandPrince, BDF, NDF)
            result = simulate_pb_test(free_fall, method_type; t_end=2.0, n_steps=20)
            outputs = result.outputs["net"]
            @test maximum(abs, outputs[1, :] .- acceleration_m_s2 .* result.t) <= 1e-10
            @test maximum(abs, outputs[2, :] .- (0.5 * acceleration_m_s2) .* result.t .^ 2) <= 1e-10
        end
    end

    @testset "4. P1~P3의 독립 기준해" begin
        for name in PB_MODELS
            reference = pb_translational_reference(name)
            limits = getproperty(PB_REFERENCE_LIMITS, Symbol(name))
            system = build_pb_system(name)
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_pb_test(system, method_type)
                outputs = pb_translational_output_matrix(result, name)
                @test pb_translational_relative_error(outputs, reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "5. P2의 인터페이스 방향" begin
        base = build_pb_system("P2"; interface_port=:B)
        follower = build_pb_system("P2"; interface_port=:F)
        for method_type in (DormandPrince, BDF, NDF)
            expected = pb_translational_output_matrix(simulate_pb_test(base, method_type), "P2")
            observed = pb_translational_output_matrix(simulate_pb_test(follower, method_type), "P2")
            @test pb_translational_relative_error(observed, expected) <= 1e-12
        end
    end

    @testset "6. 운동 센서의 출력 선택" begin
        @test component_outputs(TranslationalMotionSensorPB(; velocity=true, position=true)) == 2
        @test component_outputs(TranslationalMotionSensorPB(; velocity=true, position=false)) == 1
        @test component_outputs(TranslationalMotionSensorPB(; velocity=false, position=true)) == 1
        @test component_outputs(TranslationalMotionSensorPB(; velocity=false, position=false)) == 0
    end

    @testset "7. CLI와 API의 일치" begin
        path = joinpath(REPO, "examples", "system", "pb_translational.toml")
        case = load_case(path)
        expected = simulate_pb_test(build_pb_system("P1"), BDF; rtol=1e-8, atol=1e-11)
        @test run_case(case) == expected
        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $path`
        @test read(command, String) == "Case: pb_translational (system)\n" * result_summary(case, expected) * "\n"

        mktempdir() do directory
            case_path = joinpath(directory, "pb_translational.toml")
            expected_p2 = simulate_pb_test(build_pb_system("P2"; interface_port=:F), BDF; rtol=1e-8, atol=1e-11)
            expected_p3 = simulate_pb_test(build_pb_system("P3"), BDF; rtol=1e-8, atol=1e-11)
            write(case_path, pb_case_text("P2", PB_P2_CASE_BLOCKS))
            @test run_case(load_case(case_path)) == expected_p2
            write(case_path, pb_case_text("P3", PB_P3_CASE_BLOCKS))
            @test run_case(load_case(case_path)) == expected_p3

            for (blocks, setting) in ((PB_P3_CASE_BLOCKS, "reference = \"absolute\"" => "reference = \"relative\""),
                    (PB_P2_CASE_BLOCKS, "position_based_port = \"Fpb\"" => "position_based_port = \"C\""),
                    (PB_P3_CASE_BLOCKS, "gravity = 3.7" => "gravity = -1.0"))
                write(case_path, pb_case_text("invalid_pb", replace(blocks, setting)))
                @test_throws ArgumentError run_case(load_case(case_path))
            end
        end
    end
end
