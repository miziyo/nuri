# Wheel and Axle (AB-PB)의 매개변수, 축 연결, 일률 보존, 망 조립과 사례 설정을 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "wheel_axle_ab_pb_fixtures.jl"))
using .WheelAxleABPBFixtures

function simulate_wheel_axle_ab_pb(system, method_type, t_end; rtol=1e-10, atol=1e-13, n_steps=WHEEL_AXLE_AB_PB_STEPS)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

const WHEEL_AXLE_W2_COMPONENTS = """
[[block.component]]
name = "torque"
type = "torque_actuator_ab"
nodes = ["ground", "r2"]

[[block.component]]
name = "inertia"
type = "inertia_ab"
nodes = ["r2", "r9"]
inertia = 0.005

[[block.component]]
name = "wheel"
type = "wheel_and_axle_ab_pb"
nodes = ["r1", "r2", "t1"]
R = 0.1
or = "negative"

[[block.component]]
name = "rotational_spring"
type = "rotational_spring_ab"
nodes = ["ground", "r1"]
stiffness = 2.0
theta_rel_unloaded = 0.0
theta_rel = 0.1

[[block.component]]
name = "mass"
type = "mass_pb"
nodes = ["t1"]
mass = 0.5

[[block.component]]
name = "translational_spring"
type = "translational_spring_pb"
nodes = ["ground", "t1"]
stiffness = 200.0
rest_length = 0.05
length = 0.08

[[block.component]]
name = "translational_damper"
type = "translational_damper_pb"
nodes = ["ground", "t1"]
damping = 1.0

[[block.component]]
name = "motion"
type = "rotational_motion_sensor_ab"
nodes = ["r1"]
reference = "absolute"
velocity_port = false

[[block.component]]
name = "load_motion"
type = "translational_motion_sensor_pb"
nodes = ["t1"]
reference = "absolute"
"""

function wheel_axle_ab_pb_case_text(components)
    return """
    [case]
    name = "wheel_axle_w2"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-8
    absolute_tolerance = 1e-11
    t_end = 2.0
    n_steps = 200

    [[block]]
    name = "u1"
    type = "sine_wave"
    amplitude = 0.2
    bias = 0.0
    frequency_SI = 1.5
    phase = 0.4

    [[block]]
    name = "net"
    type = "physical_network"

    $components
    [[connection]]
    from = "u1:1"
    to = "net:1"
    """
end

@testset "Wheel and Axle (AB-PB)" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError WheelAndAxleABPB(; radius_m=0)
        @test_throws ArgumentError WheelAndAxleABPB(; radius_m=-0.05)
        @test_throws ArgumentError WheelAndAxleABPB(; radius_m=NaN)
        @test_throws ArgumentError WheelAndAxleABPB(; radius_m="0.05")
        @test_throws ArgumentError WheelAndAxleABPB(; orientation=:up)
        @test_throws ArgumentError WheelAndAxleABPB(; orientation="positive")
        @test WheelAndAxleABPB(; radius_m=0.2).signed_radius_m == 0.2
        @test WheelAndAxleABPB(; radius_m=0.2, orientation=:negative).signed_radius_m == -0.2
    end

    @testset "2. 축 연결 Br = Fr" begin
        # Br의 시작 각 0.3이 Fr로 옮겨진다: Fr 쪽 스프링의 상태가 0.3에서 시작한다.
        network = PhysicalNetwork()
        add_component!(network, "spring_b", RotationalSpringAB(; initial_relative_angle_rad=0.3), "ground", "r1")
        add_component!(network, "wheel", WheelAndAxleABPB(), "r1", "r2", "t1")
        add_component!(network, "spring_f", RotationalSpringAB(), "r2", "ground")
        @test NetworkBlock(network).initial == [0.3, -0.3]

        # Fr 쪽에 다른 시작 각을 주면 연결이 어긋난다.
        add_component!(network, "spring_conflict", RotationalSpringAB(; initial_relative_angle_rad=0.2), "ground", "r2")
        @test_throws ArgumentError NetworkBlock(network)
    end

    @testset "3. 일률 보존과 속도 관계" begin
        # 입력 없이 감쇠가 없는 W2: E = ½(J + m R²) ω² + ½ k_r θ² + ½ k_t (x − x_rest)²가 일정하다.
        inertia_kg_m2 = 0.005
        mass_kg = 0.5
        radius_m = 0.1
        rotational_stiffness = 2.0
        translational_stiffness = 200.0
        rest_length_m = 0.05
        for orientation in (:positive, :negative)
            network = PhysicalNetwork()
            add_component!(network, "inertia", InertiaAB(; inertia_kg_m2, initial_velocity_rad_s=3), "r2", "r9")
            add_component!(network, "wheel", WheelAndAxleABPB(; radius_m, orientation), "r1", "r2", "t1")
            spring = RotationalSpringAB(; stiffness_N_m_rad=rotational_stiffness, initial_relative_angle_rad=0.1)
            add_component!(network, "rotational_spring", spring, "ground", "r1")
            sign = orientation === :positive ? 1.0 : -1.0
            add_component!(network, "mass", MassPB(; mass_kg, initial_velocity_m_s=sign * radius_m * 3), "t1")
            translational_spring = TranslationalSpringPB(; stiffness_N_m=translational_stiffness,
                rest_length_m, initial_length_m=0.08)
            add_component!(network, "translational_spring", translational_spring, "ground", "t1")
            add_component!(network, "motion", RotationalMotionSensorAB(; reference=:absolute), "r1")
            add_component!(network, "load_motion", TranslationalMotionSensorPB(; reference=:absolute), "t1")
            system = BlockSystem()
            add_block!(system, "net", NetworkBlock(network))
            result = simulate_wheel_axle_ab_pb(system, DormandPrince, 2.0)
            outputs = result.outputs["net"]
            angular_velocity = outputs[1, :]
            angle = outputs[2, :]
            velocity = outputs[3, :]
            position = outputs[4, :]
            energy = @. 0.5 * (inertia_kg_m2 + mass_kg * radius_m^2) * angular_velocity^2 +
                0.5 * rotational_stiffness * angle^2 + 0.5 * translational_stiffness * (position - rest_length_m)^2
            # 측정 (2026-12-14): 에너지 7.6e-10, 속도 1.5e-15, 위치 1.6e-15.
            @test maximum(abs, energy .- energy[1]) <= 4e-9 * energy[1]
            @test maximum(abs, velocity .- sign * radius_m .* angular_velocity) <= 1e-12
            @test maximum(abs, position .- (0.08 .+ sign * radius_m .* (angle .- 0.1))) <= 1e-12
        end
    end

    @testset "4. 독립 기준해" begin
        for name in WHEEL_AXLE_AB_PB_MODELS
            system = build_wheel_axle_ab_pb_system(name)
            reference = wheel_axle_ab_pb_reference(name)
            limits = getproperty(WHEEL_AXLE_AB_PB_REFERENCE_LIMITS, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_wheel_axle_ab_pb(system, method_type, wheel_axle_ab_pb_end_s(name))
                @test wheel_axle_ab_pb_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "5. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "wheel_axle_ab_pb.toml")
        expected = simulate_wheel_axle_ab_pb(build_wheel_axle_ab_pb_system("W1"), BDF, 3.0; rtol=1e-8, atol=1e-11)
        @test run_case(load_case(example_path)) == expected

        mktempdir() do directory
            case_path = joinpath(directory, "wheel.toml")
            write(case_path, wheel_axle_ab_pb_case_text(WHEEL_AXLE_W2_COMPONENTS))
            expected = simulate_wheel_axle_ab_pb(build_wheel_axle_ab_pb_system("W2"), BDF, 2.0; rtol=1e-8, atol=1e-11)
            @test run_case(load_case(case_path)) == expected

            invalid_radius = replace(WHEEL_AXLE_W2_COMPONENTS, "R = 0.1" => "R = 0.0")
            write(case_path, wheel_axle_ab_pb_case_text(invalid_radius))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_orientation = replace(WHEEL_AXLE_W2_COMPONENTS, "or = \"negative\"" => "or = \"up\"")
            write(case_path, wheel_axle_ab_pb_case_text(invalid_orientation))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
