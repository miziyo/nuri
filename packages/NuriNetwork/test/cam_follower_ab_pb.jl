# Cam and Follower (AB-PB)의 매개변수, 표 보간, 시작 길이, 일률 보존, 망 조립과 사례 설정을 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "cam_follower_ab_pb_fixtures.jl"))
using .CamFollowerABPBFixtures

function simulate_cam_follower_ab_pb(system, method_type, t_end; rtol=1e-10, atol=1e-13, n_steps=CAM_FOLLOWER_AB_PB_STEPS)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

const CAM_FOLLOWER_C1_COMPONENTS = """
[[block.component]]
name = "velocity"
type = "angular_velocity_actuator_ab"
nodes = ["ground", "r1"]

[[block.component]]
name = "initial_angle"
type = "initial_relative_angle_ab"
nodes = ["ground", "r1"]
theta_rel = 0.0

[[block.component]]
name = "cam"
type = "cam_and_follower_ab_pb"
nodes = ["r1", "r9", "ground", "t1"]

[[block.component]]
name = "follower_spring"
type = "translational_spring_pb"
nodes = ["t1", "t2"]
stiffness = 200.0
rest_length = 0.05
length = 0.05

[[block.component]]
name = "mass"
type = "mass_pb"
nodes = ["t2"]
mass = 0.2

[[block.component]]
name = "return_spring"
type = "translational_spring_pb"
nodes = ["ground", "t2"]
stiffness = 100.0
rest_length = 0.2

[[block.component]]
name = "damper"
type = "translational_damper_pb"
nodes = ["ground", "t2"]
damping = 0.5

[[block.component]]
name = "follower_motion"
type = "translational_motion_sensor_pb"
nodes = ["t1"]
reference = "absolute"
velocity_port = false

[[block.component]]
name = "mass_motion"
type = "translational_motion_sensor_pb"
nodes = ["t2"]
reference = "absolute"
"""

function cam_follower_ab_pb_case_text(components)
    return """
    [case]
    name = "cam_follower_c1"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-8
    absolute_tolerance = 1e-11
    t_end = 4.0
    n_steps = 200

    [[block]]
    name = "u1"
    type = "sine_wave"
    amplitude = 2.0
    bias = 3.0
    frequency_SI = 0.5
    phase = 0.0

    [[block]]
    name = "net"
    type = "physical_network"

    $components
    [[connection]]
    from = "u1:1"
    to = "net:1"
    """
end

@testset "Cam and Follower (AB-PB)" begin
    @testset "1. 매개변수 검사" begin
        angles_rad = [0.0, 2.0, 4.0]
        lengths_m = [0.2, 0.25, 0.3]
        @test_throws ArgumentError CamAndFollowerABPB(; angles_rad=[0.0, 2.0], lengths_m=[0.2, 0.25])
        @test_throws ArgumentError CamAndFollowerABPB(; angles_rad, lengths_m=[0.2, 0.25])
        @test_throws ArgumentError CamAndFollowerABPB(; angles_rad=[-0.1, 2.0, 4.0], lengths_m)
        @test_throws ArgumentError CamAndFollowerABPB(; angles_rad=[0.0, 2.0, 2π], lengths_m)
        @test_throws ArgumentError CamAndFollowerABPB(; angles_rad=[0.0, 2.0, 2.0], lengths_m)
        @test_throws ArgumentError CamAndFollowerABPB(; angles_rad=[0.0, 3.0, 2.0], lengths_m)
        @test_throws ArgumentError CamAndFollowerABPB(; angles_rad, lengths_m=[0.2, 0.0, 0.3])
        @test_throws ArgumentError CamAndFollowerABPB(; angles_rad, lengths_m=[0.2, NaN, 0.3])
        @test_throws ArgumentError CamAndFollowerABPB(; angles_rad="0 2 4", lengths_m)
        @test_throws ArgumentError CamAndFollowerABPB(; angles_rad, lengths_m, eccentricity_m=NaN)
        # 피치 반지름: √(0.2² − e²) > |e| ⇔ e² < 0.02.
        @test_throws ArgumentError CamAndFollowerABPB(; angles_rad, lengths_m, eccentricity_m=0.15)
        @test CamAndFollowerABPB(; angles_rad, lengths_m, eccentricity_m=0.14).eccentricity_m == 0.14
        @test CamAndFollowerABPB(; angles_rad, lengths_m, eccentricity_m=-0.14).eccentricity_m == -0.14
        @test derived_displacement_links(MassPB(), [0.0]) == ()
    end

    @testset "2. 표 보간과 2π 감기" begin
        # θ₁ = 0.2 > 0인 표는 감은 각 2π에서 끊긴다. 기대값은 MATLAB R2026a makima와 가중 중심 차분으로 계산했다.
        angles_rad = [0.2, 0.9, 1.5, 2.4, 3.0, 3.9, 4.6, 5.2, 5.9]
        lengths_m = 0.1 .+ 0.03 .* cos.(angles_rad) .+ 0.01 .* sin.(2 .* angles_rad)
        cam = CamAndFollowerABPB(; angles_rad, lengths_m)
        query_angles_rad = [0, 1e-9, 0.1, 0.2, 0.55, 3.3, 5.9, 6.1, 6.2831853061795861, -0.3, 7, -7.5]
        expected_lengths_m = [0.12971079825277412, 0.1297107982741294, 0.13169684326444236, 0.13329618075832375,
            0.13401828679444569, 0.073766004838147645, 0.12088910207454986, 0.12554890432558999,
            0.12979538469317192, 0.12275769455701448, 0.13196674665042443, 0.1039227428797788]
        expected_rates_m_rad = [0.014468102304920233, 0.014468102277448014, 0.011564049874444222,
            0.0084182233185318492, -0.0082351683724794268, 0.014267185451526471, 0.021417249605848857,
            0.019561457655586523, 0.014724271242990384, 0.021236281528259411, -0.017326527456178156,
            0.015367696430240576]
        for (angle_rad, length_m, rate_m_rad) in zip(query_angles_rad, expected_lengths_m, expected_rates_m_rad)
            @test isapprox(NuriNetwork.cam_length(cam, angle_rad), length_m; atol=1e-15)
            @test isapprox(NuriNetwork.cam_rate(cam, angle_rad), rate_m_rad; atol=1e-15)
        end
    end

    @testset "3. 시작 길이 x_F − x_B = L(θ0)" begin
        cam = CamAndFollowerABPB()
        network = PhysicalNetwork()
        add_component!(network, "angle", InitialRelativeAngleAB(; relative_angle_rad=0.4), "ground", "r1")
        add_component!(network, "inertia", InertiaAB(; initial_velocity_rad_s=3), "r1", "r8")
        add_component!(network, "cam", cam, "r1", "r9", "ground", "t1")
        add_component!(network, "spring", TranslationalSpringPB(), "ground", "t1")
        # 상태 순서: 관성 ω, 캠 축 각 θ, 스프링 길이.
        @test NetworkBlock(network).initial == [3.0, 0.4, NuriNetwork.cam_length(cam, 0.4)]

        # 다른 시작 길이를 주면 연결이 어긋난다.
        add_component!(network, "spring_conflict", TranslationalSpringPB(; initial_length_m=0.5), "ground", "t1")
        @test_throws ArgumentError NetworkBlock(network)
    end

    @testset "4. 일률 보존" begin
        # 토크 입력이 없는 관성과 질량 없는 스프링 종동절: E = ½Jω² + ½k(x − x_rest)²가 일정하다.
        inertia_kg_m2 = 0.01
        stiffness_N_m = 50.0
        rest_length_m = 0.25
        network = PhysicalNetwork()
        add_component!(network, "inertia", InertiaAB(; inertia_kg_m2, initial_velocity_rad_s=10), "r1", "r8")
        add_component!(network, "cam", CamAndFollowerABPB(), "r1", "r9", "ground", "t1")
        add_component!(network, "spring", TranslationalSpringPB(; stiffness_N_m, rest_length_m), "ground", "t1")
        add_component!(network, "motion", RotationalMotionSensorAB(; reference=:absolute, angle=false), "r1")
        add_component!(network, "follower", TranslationalMotionSensorPB(; reference=:absolute, velocity=false), "t1")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        result = simulate_cam_follower_ab_pb(system, DormandPrince, 2.0)
        angular_velocity = result.outputs["net"][1, :]
        position = result.outputs["net"][2, :]
        energy = @. 0.5 * inertia_kg_m2 * angular_velocity^2 + 0.5 * stiffness_N_m * (position - rest_length_m)^2
        # 스프링이 축을 늦추고 다시 밀어 ω가 바뀐다.
        @test maximum(angular_velocity) - minimum(angular_velocity) > 0.1
        # 측정 (2026-12-14): 에너지 상대 변화 2.2e-10, ω 범위 7.09~10 rad/s.
        @test maximum(abs, energy .- energy[1]) <= 9e-10 * energy[1]
    end

    @testset "5. 관성과 종동절 질량의 직접 연결" begin
        # v = Y′(θ) ω의 계수가 상태에 따라 바뀐다. 손실이 없으므로 ½ J ω² + ½ m v²가 일정하다.
        cam = CamAndFollowerABPB()
        inertia_kg_m2, mass_kg, speed_rad_s = 0.02, 5.0, 3.0
        network = PhysicalNetwork()
        add_component!(network, "inertia", InertiaAB(; inertia_kg_m2, initial_velocity_rad_s=speed_rad_s), "r1", "r8")
        add_component!(network, "cam", cam, "r1", "r9", "ground", "t1")
        add_component!(network, "mass", MassPB(; mass_kg, initial_velocity_m_s=speed_rad_s * NuriNetwork.cam_rate(cam, 0.0)), "t1")
        add_component!(network, "shaft_motion", RotationalMotionSensorAB(; reference=:absolute), "r1")
        add_component!(network, "follower_motion", TranslationalMotionSensorPB(; reference=:absolute), "t1")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        for method_type in (DormandPrince, BDF)
            result = simulate_cam_follower_ab_pb(system, method_type, 4.0; rtol=1e-9, atol=1e-10)
            angular_velocity, angle, velocity, _ = eachrow(result.outputs["net"])
            energy = @. inertia_kg_m2 * angular_velocity^2 / 2 + mass_kg * velocity^2 / 2
            @test maximum(angular_velocity) - minimum(angular_velocity) > 0.1
            # 측정 (2026-12-25): DormandPrince 1.1e-6, BDF 1.7e-8.
            @test maximum(abs, energy ./ energy[1] .- 1) < 5e-6
            @test maximum(abs, velocity .- NuriNetwork.cam_rate.(Ref(cam), angle) .* angular_velocity) < 1e-8
        end
    end

    @testset "6. 독립 기준해" begin
        for name in CAM_FOLLOWER_AB_PB_MODELS
            system = build_cam_follower_ab_pb_system(name)
            reference = cam_follower_ab_pb_reference(name)
            limits = getproperty(CAM_FOLLOWER_AB_PB_REFERENCE_LIMITS, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_cam_follower_ab_pb(system, method_type, cam_follower_ab_pb_end_s(name))
                @test cam_follower_ab_pb_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "7. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "cam_follower_ab_pb.toml")
        expected = simulate_cam_follower_ab_pb(build_cam_follower_ab_pb_system("C2"), BDF, 3.0; rtol=1e-8, atol=1e-11)
        @test run_case(load_case(example_path)) == expected

        mktempdir() do directory
            case_path = joinpath(directory, "cam.toml")
            write(case_path, cam_follower_ab_pb_case_text(CAM_FOLLOWER_C1_COMPONENTS))
            expected = simulate_cam_follower_ab_pb(build_cam_follower_ab_pb_system("C1"), BDF, 4.0; rtol=1e-8, atol=1e-11)
            @test run_case(load_case(case_path)) == expected

            table = "theta_TLU = [0.0, 3.0, 2.0]\nlength_TLU = [0.2, 0.25, 0.3]\n"
            invalid_angles = replace(CAM_FOLLOWER_C1_COMPONENTS, "nodes = [\"r1\", \"r9\", \"ground\", \"t1\"]\n" =>
                "nodes = [\"r1\", \"r9\", \"ground\", \"t1\"]\n" * table)
            write(case_path, cam_follower_ab_pb_case_text(invalid_angles))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_eccentricity = replace(CAM_FOLLOWER_C1_COMPONENTS, "nodes = [\"r1\", \"r9\", \"ground\", \"t1\"]\n" =>
                "nodes = [\"r1\", \"r9\", \"ground\", \"t1\"]\neccentricity = 0.2\n")
            write(case_path, cam_follower_ab_pb_case_text(invalid_eccentricity))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
