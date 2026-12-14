# 등온 액체 기계 변환기의 매개변수, 힘과 유량의 닫힌 식, 질량 보존, 기준해 비교와 사례 설정을 검증한다.

using NuriODE: BDF, NDF

include(joinpath(REPO, "benchmarks", "il_converters_fixtures.jl"))
using .ILConvertersFixtures

function simulate_il_converters(system, method_type, t_end; rtol=1e-10, atol=1e-13, n_steps=IL_CONVERTERS_STEPS)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

# 입력 u1 = bias (상수)를 망 입력 1에 연결하고 마지막 시각의 출력을 반환한다.
function il_converter_outputs(network, bias; t_end=0.01, n_steps=2)
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude=0.0, bias, frequency_Hz=1.0, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("u1", 1), ("net", 1))
    return simulate_il_converters(system, BDF, t_end; n_steps)
end

const IL_CONVERTERS_CASE_COMPONENTS = """
[[block.component]]
name = "reservoir"
type = "reservoir_il"
nodes = ["n0"]

[[block.component]]
name = "pressure_source"
type = "pressure_source_il"
nodes = ["n0", "n1"]

[[block.component]]
name = "flow_sensor"
type = "flow_rate_sensor_il"
nodes = ["n1", "n2"]

[[block.component]]
name = "restriction"
type = "local_restriction_il"
nodes = ["n2", "n3"]
restriction_type = "fixed"
restriction_area = 2e-6

[[block.component]]
name = "converter"
type = "translational_mechanical_converter_il"
nodes = ["n3", "m1", "ground"]
interface_area = 1e-3
dead_volume = 2e-5
x0 = 0.01

[[block.component]]
name = "mass"
type = "mass"
nodes = ["m1"]
mass = 1.0

[[block.component]]
name = "spring"
type = "translational_spring"
nodes = ["m1", "ground"]
spr_rate = 2e4

[[block.component]]
name = "damper"
type = "translational_damper"
nodes = ["m1", "ground"]
D = 20.0

[[block.component]]
name = "pressure_sensor"
type = "pressure_sensor_il"
nodes = ["n3"]
pressure_measure = "absolute"

[[block.component]]
name = "motion_sensor"
type = "translational_motion_sensor"
nodes = ["m1", "ground"]
"""

# C2: 회전 변환기, 음 방향, 입력 각도, 지정 환경 압력, 압축성 없음, 물성 블록을 CLI로 지난다.
const IL_CONVERTERS_C2_CASE = """
    [case]
    name = "il_converters_c2"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-8
    absolute_tolerance = 1e-11
    t_end = 1.0
    n_steps = 200

    [[block]]
    name = "u1"
    type = "sine_wave"
    amplitude = 2e5
    bias = 1e5
    frequency_SI = 1.0
    phase = 0.0

    [[block]]
    name = "u2"
    type = "sine_wave"
    amplitude = 0.3
    bias = -0.6
    frequency_SI = 0.5
    phase = 0.0

    [[block]]
    name = "net"
    type = "physical_network"

    [[block.component]]
    name = "properties"
    type = "isothermal_liquid_properties_il"
    nodes = ["n0"]
    rho_L_atm = 850.0
    bulk_modulus_model = "linear"
    beta_L_atm = 1.5e9
    beta_gain = 6.0
    nu_atm = 4e-5
    air_fraction = 0.01
    polytropic_index = 1.4
    rho_g_atm = 1.225
    air_dissolution_model = true
    p_crit = 2e6

    [[block.component]]
    name = "reservoir"
    type = "reservoir_il"
    nodes = ["n0"]
    pressure_spec = "specified"
    reservoir_pressure = 2e5

    [[block.component]]
    name = "pressure_source"
    type = "pressure_source_il"
    nodes = ["n0", "n1"]

    [[block.component]]
    name = "inlet_leakage"
    type = "laminar_leakage_il"
    nodes = ["n1", "n2"]
    diameter = 1e-3
    length = 0.5

    [[block.component]]
    name = "converter_a"
    type = "rotational_mechanical_converter_il"
    nodes = ["n2", "sh", "ground"]
    volume_displacement = 2e-5
    dead_volume = 5e-5
    mech_orientation = "negative"
    rotation_spec = "input_signal"
    pressure_spec = "specified"
    environment_pressure = 1.5e5
    p0 = 2e5

    [[block.component]]
    name = "converter_b"
    type = "rotational_mechanical_converter_il"
    nodes = ["n3", "sh", "ground"]
    volume_displacement = 1e-5
    dead_volume = 1e-5
    theta0 = 0.3
    dynamic_compressibility = false
    p_nominal = 2e5

    [[block.component]]
    name = "chamber"
    type = "constant_volume_chamber_il"
    nodes = ["n3"]
    volume = 1e-4
    p_I = 2e5

    [[block.component]]
    name = "outlet_leakage"
    type = "laminar_leakage_il"
    nodes = ["n3", "n0"]
    diameter = 1e-3
    length = 0.5

    [[block.component]]
    name = "inertia"
    type = "inertia"
    nodes = ["sh"]
    inertia = 1e-3

    [[block.component]]
    name = "damper"
    type = "rotational_damper"
    nodes = ["sh", "ground"]
    D = 0.02

    [[block.component]]
    name = "pressure_sensor_2"
    type = "pressure_sensor_il"
    nodes = ["n2"]
    pressure_measure = "absolute"

    [[block.component]]
    name = "pressure_sensor_3"
    type = "pressure_sensor_il"
    nodes = ["n3"]
    pressure_measure = "absolute"

    [[block.component]]
    name = "motion_sensor"
    type = "rotational_motion_sensor"
    nodes = ["sh", "ground"]

    [[connection]]
    from = "u1:1"
    to = "net:1"

    [[connection]]
    from = "u2:1"
    to = "net:2"
    """

function il_converters_case_text(components)
    return """
    [case]
    name = "il_converters_c1"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-8
    absolute_tolerance = 1e-11
    t_end = 1.0
    n_steps = 200

    [[block]]
    name = "u1"
    type = "sine_wave"
    amplitude = 2.5e5
    bias = 3e5
    frequency_SI = 2.0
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

@testset "등온 액체 기계 변환기 (IL)" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError TranslationalMechanicalConverterIL(; interface_area_m2=0)
        @test_throws ArgumentError TranslationalMechanicalConverterIL(; dead_volume_m3=-1)
        @test_throws ArgumentError TranslationalMechanicalConverterIL(; orientation=:up)
        @test_throws ArgumentError TranslationalMechanicalConverterIL(; displacement_spec=:fixed)
        @test_throws ArgumentError TranslationalMechanicalConverterIL(; initial_displacement_m=-0.01)
        @test_throws ArgumentError TranslationalMechanicalConverterIL(; orientation=:negative, initial_displacement_m=0.01)
        @test_throws ArgumentError TranslationalMechanicalConverterIL(; environment_spec=:gauge)
        @test_throws ArgumentError TranslationalMechanicalConverterIL(; environment_pressure_Pa=-1)
        @test_throws ArgumentError TranslationalMechanicalConverterIL(; dynamic_compressibility=1)
        @test_throws ArgumentError TranslationalMechanicalConverterIL(; initial_pressure_Pa=0)
        @test_throws ArgumentError RotationalMechanicalConverterIL(; volume_displacement_m3_rad=0)
        @test_throws ArgumentError RotationalMechanicalConverterIL(; rotation_spec="input_signal")
        @test_throws ArgumentError RotationalMechanicalConverterIL(; initial_angle_rad=NaN)
        @test_throws ArgumentError TranslationalMechanicalConverterILPB(; interface_area_m2=0)
        @test_throws ArgumentError TranslationalMechanicalConverterILPB(; nominal_pressure_Pa=-1)
        # 입력 변위이면 시작 변위의 부호를 검사하지 않는다.
        @test RotationalMechanicalConverterIL(; rotation_spec=:input_signal, initial_angle_rad=-1) isa Component
        # 시작 압력과 공칭 압력은 망에서 물성을 받은 뒤 p_min과 비교한다.
        for converter in (TranslationalMechanicalConverterIL(; initial_pressure_Pa=500),
                RotationalMechanicalConverterIL(; dynamic_compressibility=false, nominal_pressure_Pa=500))
            network = PhysicalNetwork()
            add_component!(network, "properties", IsothermalLiquidPropertiesIL(; minimum_pressure_Pa=1e3), "n0")
            add_component!(network, "converter", converter, "n0", "m1", "ground")
            @test_throws ArgumentError NetworkBlock(network)
        end
    end

    @testset "2. 힘과 유량의 닫힌 식" begin
        fluid = IsothermalLiquidFluid()
        # 저장조 압력 p, 속도 원천 v_R − v_C = v. 힘 센서는 R에서 C로 흐르는 힘 S s (p − p_env)를 잰다.
        for (orientation, orientation_sign) in ((:positive, 1.0), (:negative, -1.0))
            for compressible in (true, false)
                network = PhysicalNetwork()
                add_component!(network, "reservoir", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=4e5), "n0")
                add_component!(network, "flow_sensor", FlowRateSensorIL(), "n0", "n1")
                converter = TranslationalMechanicalConverterIL(; interface_area_m2=2e-3, orientation,
                    initial_displacement_m=0.05 * orientation_sign, environment_spec=:specified,
                    environment_pressure_Pa=1.5e5, dynamic_compressibility=compressible, initial_pressure_Pa=4e5,
                    nominal_pressure_Pa=2e5)
                add_component!(network, "converter", converter, "n1", "m1", "ground")
                add_component!(network, "velocity", ControlledVelocitySource(), "m2", "ground")
                add_component!(network, "force_sensor", ForceSensor(), "m1", "m2")
                outputs = il_converter_outputs(network, 0.3).outputs["net"][:, end]
                @test outputs[2] ≈ 2e-3 * orientation_sign * (4e5 - 1.5e5) rtol = 1e-13
                if compressible
                    # 압력이 일정하면 dρ/dt = 0이므로 ṁ = ρ(p) S s v다.
                    @test outputs[1] ≈ NuriNetwork.liquid_density(fluid, 4e5) * 2e-3 * orientation_sign * 0.3 rtol = 1e-9
                else
                    @test outputs[1] ≈ NuriNetwork.liquid_density(fluid, 2e5) * 2e-3 * orientation_sign * 0.3 rtol = 1e-13
                end
            end
        end
        # 회전: 토크 D s (p − p_env) [N·m], 유량 ρ(p_nom) D s ω.
        network = PhysicalNetwork()
        add_component!(network, "reservoir", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5), "n0")
        add_component!(network, "flow_sensor", FlowRateSensorIL(), "n0", "n1")
        converter = RotationalMechanicalConverterIL(; volume_displacement_m3_rad=5e-5, dynamic_compressibility=false)
        add_component!(network, "converter", converter, "n1", "r1", "ground")
        add_component!(network, "velocity", ControlledAngularVelocitySource(), "r2", "ground")
        add_component!(network, "torque_sensor", TorqueSensor(), "r1", "r2")
        outputs = il_converter_outputs(network, 2.0).outputs["net"][:, end]
        @test outputs[1] ≈ NuriNetwork.liquid_density(fluid, 101325) * 5e-5 * 2.0 rtol = 1e-13
        @test outputs[2] ≈ 5e-5 * (3e5 - 101325) rtol = 1e-13
        # IL-PB: B에서 F로 흐르는 힘 S (p − p_env), 유량 ρ(p_nom) S (v_F − v_B).
        network = PhysicalNetwork()
        add_component!(network, "reservoir", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5), "n0")
        add_component!(network, "flow_sensor", FlowRateSensorIL(), "n0", "n1")
        converter = TranslationalMechanicalConverterILPB(; interface_area_m2=1e-3, dynamic_compressibility=false)
        add_component!(network, "converter", converter, "ground", "t1", "n1")
        add_component!(network, "velocity", TranslationalVelocityActuatorPB(), "t2", "ground")
        add_component!(network, "force_sensor", ForceSensorPB(), "t1", "t2")
        outputs = il_converter_outputs(network, -0.4).outputs["net"][:, end]
        @test outputs[1] ≈ NuriNetwork.liquid_density(fluid, 101325) * 1e-3 * 0.4 rtol = 1e-13
        # 변환기가 F (t1)를 S (p − p_env)로 밀고, 그 힘이 센서 B (t1)에서 F (t2)로 지난다.
        @test outputs[2] ≈ 1e-3 * (3e5 - 101325) rtol = 1e-13
    end

    @testset "3. 닫힌 체적의 질량 보존" begin
        # 액체 포트에 압력 센서만 두고 접면을 일정 속도로 움직이면 ρ(p(t)) V(t) = ρ(p₀) V₀다.
        for fluid_keywords in ((;), IL_CONVERTERS_C2_FLUID)
            fluid = IsothermalLiquidFluid(; fluid_keywords...)
            network = PhysicalNetwork()
            add_component!(network, "properties", IsothermalLiquidPropertiesIL(; fluid_keywords...), "n1")
            converter = TranslationalMechanicalConverterIL(; interface_area_m2=1e-3, dead_volume_m3=1e-4,
                initial_displacement_m=0.1, initial_pressure_Pa=3e5)
            add_component!(network, "converter", converter, "n1", "m1", "ground")
            add_component!(network, "velocity", ControlledVelocitySource(), "m1", "ground")
            add_component!(network, "pressure_sensor", PressureSensorIL(; pressure_measure=:absolute), "n1")
            result = il_converter_outputs(network, -0.005; t_end=1.0, n_steps=100)
            pressure_Pa = result.outputs["net"][1, :]
            volume_m3 = 1e-4 .+ 1e-3 .* (0.1 .- 0.005 .* result.t)
            stored_kg = NuriNetwork.liquid_density.(Ref(fluid), pressure_Pa) .* volume_m3
            initial_kg = NuriNetwork.liquid_density(fluid, 3e5) * 2e-4
            # 측정 (2026-12-15): 기본 물성 1.7e-11, 공기 용해 물성 3.4e-11.
            @test maximum(abs, stored_kg .- initial_kg) / initial_kg <= 2e-10
            @test pressure_Pa[end] > 3e5
        end
    end

    @testset "4. 독립 기준해" begin
        for name in IL_CONVERTERS_MODELS
            system = build_il_converters_system(name)
            reference = il_converters_reference(name)
            limits = getproperty(IL_CONVERTERS_REFERENCE_LIMITS, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_il_converters(system, method_type, IL_CONVERTERS_END_S)
                @test il_converters_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "5. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "il_converters.toml")
        expected = simulate_il_converters(build_il_converters_system("C3"), DormandPrince, 1.0; rtol=1e-8, atol=1e-11)
        @test run_case(load_case(example_path)) == expected

        mktempdir() do directory
            case_path = joinpath(directory, "converter.toml")
            write(case_path, il_converters_case_text(IL_CONVERTERS_CASE_COMPONENTS))
            expected = simulate_il_converters(build_il_converters_system("C1"), BDF, 1.0; rtol=1e-8, atol=1e-11)
            @test run_case(load_case(case_path)) == expected

            write(case_path, IL_CONVERTERS_C2_CASE)
            expected = simulate_il_converters(build_il_converters_system("C2"), BDF, 1.0; rtol=1e-8, atol=1e-11)
            @test run_case(load_case(case_path)) == expected

            invalid_area = replace(IL_CONVERTERS_CASE_COMPONENTS, "interface_area = 1e-3" => "interface_area = 0.0")
            write(case_path, il_converters_case_text(invalid_area))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_spec = replace(IL_CONVERTERS_CASE_COMPONENTS, "x0 = 0.01" => "x0 = 0.01\ndisplacement_spec = \"fixed\"")
            write(case_path, il_converters_case_text(invalid_spec))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
