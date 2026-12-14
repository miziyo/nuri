# 각도·길이 구동기의 입력 필터, 시작 변위, 망 조립과 사례 설정을 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "ab_pb_actuator_fixtures.jl"))
using .ABPBActuatorFixtures

function simulate_ab_pb_actuator(system, method_type, t_end; rtol=1e-10, atol=1e-13, n_steps=AB_PB_ACTUATOR_STEPS)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

"""
    filtered_sine(amplitude, frequency_Hz, time_constant_s, t)

τ² f'' + 2τ f' + f = A sin(ω t), f(0) = f'(0) = 0의 해 f와 f'을 돌려준다.
특수해는 f_p = A Im(exp(iωt) / (1 + iωτ)²)이고 동차해는 (c₁ + c₂ t) exp(−t/τ)이다.
"""
function filtered_sine(amplitude, frequency_Hz, time_constant_s, t)
    omega = 2π * frequency_Hz
    gain = amplitude / (1 + im * omega * time_constant_s)^2
    particular = imag(gain * cis(omega * t))
    particular_rate = imag(im * omega * gain * cis(omega * t))
    particular_start = imag(gain)
    particular_rate_start = imag(im * omega * gain)
    c1 = -particular_start
    c2 = c1 / time_constant_s - particular_rate_start
    decay = exp(-t / time_constant_s)
    filtered = particular + (c1 + c2 * t) * decay
    filtered_rate = particular_rate + (c2 - (c1 + c2 * t) / time_constant_s) * decay
    return filtered, filtered_rate
end

const AB_PB_L1_COMPONENTS = """
[[block.component]]
name = "motion"
type = "translational_motion_sensor_pb"
nodes = ["n2"]
reference = "absolute"

[[block.component]]
name = "force"
type = "force_sensor_pb"
nodes = ["ground", "a"]

[[block.component]]
name = "actuator"
type = "length_actuator_pb"
nodes = ["a", "n1"]
filter_time_constant = 0.01
length = 0.2

[[block.component]]
name = "spring"
type = "translational_spring_pb"
nodes = ["n1", "n2"]
stiffness = 100.0
rest_length = 0.1
length = 0.1

[[block.component]]
name = "mass"
type = "mass_pb"
nodes = ["n2"]
mass = 0.5
v = 0.0

[[block.component]]
name = "damper"
type = "translational_damper_pb"
nodes = ["ground", "n2"]
damping = 1.0

[[block.component]]
name = "properties"
type = "mechanical_translational_properties_pb"
nodes = ["n2"]
gravity = 9.81
beta = $(repr(π / 6))
"""

function ab_pb_actuator_case_text(name, components)
    return """
    [case]
    name = "$name"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-8
    absolute_tolerance = 1e-11
    t_end = 3.0
    n_steps = 200

    [[block]]
    name = "u1"
    type = "sine_wave"
    amplitude = 0.05
    bias = 0.2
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

@testset "각도·길이 구동기" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError RelativeAngleActuatorAB(; filter_time_constant_s=0)
        @test_throws ArgumentError RelativeAngleActuatorAB(; filter_time_constant_s=-1e-3)
        @test_throws ArgumentError RelativeAngleActuatorAB(; filter_time_constant_s=Inf)
        @test_throws ArgumentError RelativeAngleActuatorAB(; initial_angle_rad=NaN)
        @test_throws ArgumentError RelativeAngleActuatorAB(; initial_angle_rad="0")
        @test_throws ArgumentError LengthActuatorPB(; filter_time_constant_s=0)
        @test_throws ArgumentError LengthActuatorPB(; filter_time_constant_s=NaN)
        @test_throws ArgumentError LengthActuatorPB(; initial_length_m=Inf)
        @test RelativeAngleActuatorAB(; initial_angle_rad=nothing).initial_angle_rad === nothing
        @test LengthActuatorPB(; initial_length_m=nothing).initial_length_m === nothing
    end

    @testset "2. 필터 시작 상태와 변위 연결" begin
        network = PhysicalNetwork()
        add_component!(network, "actuator", RelativeAngleActuatorAB(; initial_angle_rad=0.3), "ground", "n1")
        add_component!(network, "inertia", InertiaAB(), "n1", "n2")
        @test NetworkBlock(network).initial == [0.3, 0.0, 0.0]

        network = PhysicalNetwork()
        add_component!(network, "actuator", LengthActuatorPB(; initial_length_m=nothing), "ground", "n1")
        add_component!(network, "spring", TranslationalSpringPB(; initial_length_m=0.2), "ground", "n1")
        @test NetworkBlock(network).initial == [0.2, 0.0, 0.2]

        network = PhysicalNetwork()
        add_component!(network, "actuator", LengthActuatorPB(; initial_length_m=0.1), "ground", "n1")
        add_component!(network, "spring", TranslationalSpringPB(; initial_length_m=0.2), "ground", "n1")
        @test_throws ArgumentError NetworkBlock(network)
    end

    @testset "3. 관성 (질량) 직접 구동과 해석해" begin
        # Simscape는 Simulink 입력으로 관성을 직접 구동하는 망을 초기화하지 못한다 (문제 기록 057d).
        # Nuri에서는 필터 상태가 상대 속도를 정하므로 풀린다. 위치와 속도는 필터 해와 같아야 한다.
        amplitude = 0.2
        frequency_Hz = 1.0
        time_constant_s = 0.01
        t_end = 1.0
        for domain in (:rotational, :translational)
            network = PhysicalNetwork()
            if domain == :rotational
                actuator = RelativeAngleActuatorAB(; filter_time_constant_s=time_constant_s)
                add_component!(network, "actuator", actuator, "ground", "n1")
                add_component!(network, "inertia", InertiaAB(; inertia_kg_m2=0.01), "n1", "n2")
                add_component!(network, "motion", RotationalMotionSensorAB(; reference=:absolute), "n1")
            else
                actuator = LengthActuatorPB(; filter_time_constant_s=time_constant_s)
                add_component!(network, "actuator", actuator, "ground", "n1")
                add_component!(network, "mass", MassPB(; mass_kg=0.5), "n1")
                properties = MechanicalTranslationalPropertiesPB(; gravity_m_s2=9.81, incline_rad=π / 2)
                add_component!(network, "properties", properties, "n1")
                add_component!(network, "motion", TranslationalMotionSensorPB(; reference=:absolute), "n1")
            end
            system = BlockSystem()
            add_block!(system, "u1", SineWave(; amplitude, frequency_Hz))
            add_block!(system, "net", NetworkBlock(network))
            connect!(system, ("u1", 1), ("net", 1))
            for method_type in (DormandPrince, BDF, NDF)
                result = simulate_ab_pb_actuator(system, method_type, t_end; n_steps=100)
                outputs = result.outputs["net"]
                worst_position = 0.0
                worst_velocity = 0.0
                for (i, t) in enumerate(result.t)
                    filtered, filtered_rate = filtered_sine(amplitude, frequency_Hz, time_constant_s, t)
                    worst_velocity = max(worst_velocity, abs(outputs[1, i] - filtered_rate))
                    worst_position = max(worst_position, abs(outputs[2, i] - filtered))
                end
                @test worst_position <= 1e-9
                @test worst_velocity <= 1e-8
            end
        end
    end

    @testset "4. 독립 기준해" begin
        for name in AB_PB_ACTUATOR_MODELS
            system = build_ab_pb_actuator_system(name)
            reference = ab_pb_actuator_reference(name)
            limits = getproperty(AB_PB_ACTUATOR_REFERENCE_LIMITS, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_ab_pb_actuator(system, method_type, ab_pb_actuator_end_s(name); atol=1e-13)
                @test ab_pb_actuator_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "5. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "ab_pb_actuator.toml")
        expected = simulate_ab_pb_actuator(build_ab_pb_actuator_system("R2"), BDF, 2.0; rtol=1e-8, atol=1e-11)
        @test run_case(load_case(example_path)) == expected

        mktempdir() do directory
            case_path = joinpath(directory, "actuator.toml")
            write(case_path, ab_pb_actuator_case_text("L1", AB_PB_L1_COMPONENTS))
            expected = simulate_ab_pb_actuator(build_ab_pb_actuator_system("L1"), BDF, 3.0; rtol=1e-8, atol=1e-11)
            @test run_case(load_case(case_path)) == expected

            invalid = replace(AB_PB_L1_COMPONENTS, "filter_time_constant = 0.01" => "filter_time_constant = 0.0")
            write(case_path, ab_pb_actuator_case_text("invalid", invalid))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
