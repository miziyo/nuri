# 유압-기계 변환기의 매개변수, 밀도 비, 닫힌 식, 보존량, 기준해 비교와 사례 설정을 검증한다.

using NuriODE: BDF

# 입력 k에 상수 inputs[k]를 연결하고 마지막 시각의 망 출력을 반환한다.
function converter_outputs(network, inputs; t_end=0.01)
    system = BlockSystem()
    for (k, bias) in enumerate(inputs)
        add_block!(system, "u$k", SineWave(; amplitude=0.0, bias, frequency_Hz=1.0, phase_rad=0.0))
    end
    add_block!(system, "net", NetworkBlock(network))
    for k in eachindex(inputs)
        connect!(system, ("u$k", 1), ("net", k))
    end
    method = BDF(; relative_tolerance=1e-11, absolute_tolerance=1e-14)
    return simulate(system, method; t_end, n_steps=2).outputs["net"][:, end]
end

# 압력 원천 (ground → n0), 유량 센서 (n0 → n1), 변환기 (n1, rod, ground), 관성 또는 질량 (rod), 운동 센서의 망.
function converter_load_network(converter, load, sensor)
    network = PhysicalNetwork()
    add_component!(network, "pressure_source", HydraulicPressureSource(), "ground", "n0")
    add_component!(network, "flow_sensor", HydraulicFlowRateSensor(), "n0", "n1")
    add_component!(network, "converter", converter, "n1", "rod", "ground")
    add_component!(network, "load", load, "rod")
    add_component!(network, "motion_sensor", sensor, "rod", "ground")
    return network
end

# 속도 원천 (rod, ground), 막힌 변환기 (A = n1)와 압력 센서의 망. 입력 1은 속도, 입력 2는 (있으면) 변위다.
function closed_converter_network(converter, velocity_source)
    network = PhysicalNetwork()
    add_component!(network, "velocity_source", velocity_source, "rod", "ground")
    add_component!(network, "converter", converter, "n1", "rod", "ground")
    add_component!(network, "cap", HydraulicCap(), "n1")
    add_component!(network, "pressure_sensor", HydraulicPressureSensor(), "n1", "ground")
    return network
end

const HYDRAULIC_H4_CASE_COMPONENTS = """
    [[block.component]]
    name = "fluid"
    type = "custom_hydraulic_fluid"
    nodes = ["n1"]
    density = 860.0
    viscosity_kin = 2.5e-5
    bulk = 1.3e9
    alpha = 0.006

    [[block.component]]
    name = "pressure_source"
    type = "hydraulic_pressure_source"
    nodes = ["ground", "n0"]

    [[block.component]]
    name = "flow_sensor"
    type = "hydraulic_flow_rate_sensor"
    nodes = ["n0", "n1"]

    [[block.component]]
    name = "orifice"
    type = "constant_area_hydraulic_orifice"
    nodes = ["n1", "n2"]
    area = 1e-5
    lam_spec = "reynolds"
    Re_cr = 12.0

    [[block.component]]
    name = "converter_a"
    type = "translational_hydro_mechanical_converter"
    nodes = ["n2", "m1", "ground"]
    area = 1e-3
    or = "positive"
    compressibility = true
    displacement_spec = "calculate"
    init_pos = 0.01
    V_dead = 2e-5
    k_sh = 1.4
    initial_pressure = 0.0

    [[block.component]]
    name = "converter_b"
    type = "translational_hydro_mechanical_converter"
    nodes = ["n3", "m1", "ground"]
    area = 4e-4
    or = "negative"

    [[block.component]]
    name = "chamber"
    type = "constant_volume_hydraulic_chamber"
    nodes = ["n3"]
    ch_volume = 1e-4

    [[block.component]]
    name = "resistance"
    type = "linear_hydraulic_resistance"
    nodes = ["n3", "n4"]
    resistance = 2e9

    [[block.component]]
    name = "supply"
    type = "hydraulic_pressure_source"
    nodes = ["ground", "n4"]
    source_type = "constant"
    commanded_pressure = 1e6

    [[block.component]]
    name = "mass"
    type = "mass"
    nodes = ["m1"]
    mass = 2.0

    [[block.component]]
    name = "spring"
    type = "translational_spring"
    nodes = ["m1", "ground"]
    spr_rate = 5e4

    [[block.component]]
    name = "damper"
    type = "translational_damper"
    nodes = ["m1", "ground"]
    D = 400.0

    [[block.component]]
    name = "pressure_sensor_2"
    type = "hydraulic_pressure_sensor"
    nodes = ["n2", "ground"]

    [[block.component]]
    name = "pressure_sensor_3"
    type = "hydraulic_pressure_sensor"
    nodes = ["n3", "ground"]

    [[block.component]]
    name = "motion_sensor"
    type = "translational_motion_sensor"
    nodes = ["m1", "ground"]
    """

const HYDRAULIC_H5_CASE_COMPONENTS = """
    [[block.component]]
    name = "fluid"
    type = "custom_hydraulic_fluid"
    nodes = ["n1"]
    density = 875.0
    viscosity_kin = 2e-5
    bulk = 1.1e9
    alpha = 0.004

    [[block.component]]
    name = "pressure_source"
    type = "hydraulic_pressure_source"
    nodes = ["ground", "n0"]

    [[block.component]]
    name = "flow_sensor"
    type = "hydraulic_flow_rate_sensor"
    nodes = ["n0", "n1"]

    [[block.component]]
    name = "orifice"
    type = "constant_area_hydraulic_orifice"
    nodes = ["n1", "n2"]
    area = 1e-5
    B_lam = 0.999

    [[block.component]]
    name = "converter_a"
    type = "rotational_hydro_mechanical_converter"
    nodes = ["n2", "sh", "ground"]
    D = 2e-5
    or = "negative"
    compressibility = true
    initial_angle = 2.0
    V_dead = 5e-5
    initial_pressure = 1e5

    [[block.component]]
    name = "converter_b"
    type = "rotational_hydro_mechanical_converter"
    nodes = ["n3", "sh", "ground"]
    D = 1e-5
    compressibility = true
    rotation_spec = "input_signal"
    V_dead = 2e-5
    k_sh = 1.4
    initial_pressure = 2e6

    [[block.component]]
    name = "resistance"
    type = "linear_hydraulic_resistance"
    nodes = ["n3", "n4"]
    resistance = 2e9

    [[block.component]]
    name = "supply"
    type = "hydraulic_pressure_source"
    nodes = ["ground", "n4"]
    source_type = "constant"
    commanded_pressure = 2e6

    [[block.component]]
    name = "converter_c"
    type = "rotational_hydro_mechanical_converter"
    nodes = ["n4", "sh", "ground"]
    D = 5e-6

    [[block.component]]
    name = "inertia"
    type = "inertia"
    nodes = ["sh"]
    inertia = 2e-3

    [[block.component]]
    name = "spring"
    type = "rotational_spring"
    nodes = ["sh", "ground"]
    spr_rate = 50.0

    [[block.component]]
    name = "damper"
    type = "rotational_damper"
    nodes = ["sh", "ground"]
    D = 0.5

    [[block.component]]
    name = "pressure_sensor_2"
    type = "hydraulic_pressure_sensor"
    nodes = ["n2", "ground"]

    [[block.component]]
    name = "pressure_sensor_3"
    type = "hydraulic_pressure_sensor"
    nodes = ["n3", "ground"]

    [[block.component]]
    name = "motion_sensor"
    type = "rotational_motion_sensor"
    nodes = ["sh", "ground"]
    """

# 사인 입력 블록 목록과 망 구성 요소로 사례 파일 글을 만든다 (BDF rtol 1e-8, 0.2 s, 40 단계).
function converter_case_text(name, inputs, components)
    lines = String[]
    push!(lines, "[case]", "name = \"$name\"", "solver = \"system\"", "")
    push!(lines, "[simulation]", "method = \"bdf\"", "relative_tolerance = 1e-8", "absolute_tolerance = 1e-11",
        "t_end = 0.2", "n_steps = 40", "")
    for (k, (amplitude, bias, frequency_Hz, phase_rad)) in enumerate(inputs)
        push!(lines, "[[block]]", "name = \"u$k\"", "type = \"sine_wave\"", "amplitude = $amplitude", "bias = $bias",
            "frequency_SI = $frequency_Hz", "phase = $phase_rad", "")
    end
    push!(lines, "[[block]]", "name = \"net\"", "type = \"physical_network\"", "")
    text = join(lines, "\n") * "\n" * components
    for k in eachindex(inputs)
        text *= "\n[[connection]]\nfrom = \"u$k:1\"\nto = \"net:$k\"\n"
    end
    return text
end

@testset "058f. 유압-기계 변환기" begin
    @testset "1. 매개변수 검사와 상태 개수" begin
        @test_throws ArgumentError TranslationalHydroMechanicalConverter(; piston_area_m2=0)
        @test_throws ArgumentError RotationalHydroMechanicalConverter(; displacement_m3_rad=-1e-5)
        @test_throws ArgumentError TranslationalHydroMechanicalConverter(; orientation=:up)
        @test_throws ArgumentError TranslationalHydroMechanicalConverter(; displacement_spec=:fixed)
        @test_throws ArgumentError RotationalHydroMechanicalConverter(; rotation_spec=:fixed)
        @test_throws ArgumentError TranslationalHydroMechanicalConverter(; compressibility=true, dead_volume_m3=0)
        @test_throws ArgumentError TranslationalHydroMechanicalConverter(; compressibility=true, specific_heat_ratio=0.9)
        @test_throws ArgumentError TranslationalHydroMechanicalConverter(; compressibility=true, initial_pressure_Pa=-101325)
        @test_throws ArgumentError TranslationalHydroMechanicalConverter(; compressibility=true, initial_position_m=-0.01)
        @test_throws ArgumentError RotationalHydroMechanicalConverter(; compressibility=true, initial_angle_rad=-0.1)
        # 압축성이 없으면 체적실 매개변수를 검사하지 않는다. 입력 변위이면 시작 변위를 검사하지 않는다.
        incompressible = TranslationalHydroMechanicalConverter(; dead_volume_m3=0, specific_heat_ratio=0.5,
            initial_position_m=-1, displacement_spec=:input_signal)
        @test NuriNetwork.component_states(incompressible) == 0
        @test NuriNetwork.component_inputs(incompressible) == 0
        input_driven = RotationalHydroMechanicalConverter(; compressibility=true, rotation_spec=:input_signal,
            initial_angle_rad=-1)
        @test NuriNetwork.component_states(input_driven) == 1
        @test NuriNetwork.component_inputs(input_driven) == 1
        calculated = TranslationalHydroMechanicalConverter(; compressibility=true, initial_position_m=0.02,
            initial_pressure_Pa=3e5)
        @test NuriNetwork.component_states(calculated) == 2
        @test NuriNetwork.initial_states(calculated) == [3e5, 0.02]
        @test NuriNetwork.port_domains(input_driven) == (Hydraulic, MechanicalRotational, MechanicalRotational)
    end

    @testset "2. 밀도 비와 그 압력 미분" begin
        fluid = HydraulicFluid(; density_kg_m3=860, bulk_modulus_Pa=1.3e9, air_fraction=0.006)
        for pressure_Pa in (-5e4, 0.0, 2e5, 3e6), initial_pressure_Pa in (0.0, 1e6)
            ratio, slope = NuriNetwork.hydraulic_density_ratio(fluid, pressure_Pa, initial_pressure_Pa, 1.4)
            # 명세 식을 따로 계산한다.
            gas_ratio = 0.006 / 0.994
            gas_density = (initial_pressure_Pa + 101325) / (287.04 * 293.15)
            expected = (gas_ratio * gas_density / 860 + 1) /
                (gas_ratio * (101325 / (pressure_Pa + 101325))^(1 / 1.4) + exp(-pressure_Pa / 1.3e9))
            @test ratio ≈ expected rtol = 1e-14
            # 압력 미분은 중심 차분 (h = 1 Pa)과 맞는다.
            above, _ = NuriNetwork.hydraulic_density_ratio(fluid, pressure_Pa + 1, initial_pressure_Pa, 1.4)
            below, _ = NuriNetwork.hydraulic_density_ratio(fluid, pressure_Pa - 1, initial_pressure_Pa, 1.4)
            @test slope ≈ (above - below) / 2 rtol = 1e-6
        end
        # 공기가 없으면 ρ/ρ₀ = exp(p/β)다.
        liquid = HydraulicFluid(; bulk_modulus_Pa=1e9, air_fraction=0)
        ratio, slope = NuriNetwork.hydraulic_density_ratio(liquid, 2e6, 0.0, 1.4)
        @test ratio ≈ exp(2e-3) rtol = 1e-14
        @test slope ≈ exp(2e-3) / 1e9 rtol = 1e-14
    end

    @testset "3. 압축성 없는 변환기의 닫힌 식" begin
        # 상수 압력 P가 질량 m을 민다: v = s S P t/m, q = S s v = S² P t/m.
        area_m2 = 5e-4
        pressure_Pa = 2e6
        t_end = 0.01
        for (orientation, sign) in ((:positive, 1), (:negative, -1))
            converter = TranslationalHydroMechanicalConverter(; piston_area_m2=area_m2, orientation)
            network = converter_load_network(converter, Mass(; mass_kg=2), TranslationalMotionSensor())
            outputs = converter_outputs(network, (pressure_Pa,); t_end)
            @test outputs[3] ≈ sign * area_m2 * pressure_Pa * t_end / 2 rtol = 1e-10
            @test outputs[1] ≈ area_m2^2 * pressure_Pa * t_end / 2 rtol = 1e-10
            @test outputs[4] ≈ sign * area_m2 * pressure_Pa * t_end^2 / 4 rtol = 1e-9
        end
        # 회전: ω = s D P t/J, q = D² P t/J.
        displacement = 1.2e-4
        for (orientation, sign) in ((:positive, 1), (:negative, -1))
            converter = RotationalHydroMechanicalConverter(; displacement_m3_rad=displacement, orientation)
            network = converter_load_network(converter, Inertia(; inertia_kg_m2=0.05), RotationalMotionSensor())
            outputs = converter_outputs(network, (pressure_Pa,); t_end)
            @test outputs[3] ≈ sign * displacement * pressure_Pa * t_end / 0.05 rtol = 1e-10
            @test outputs[1] ≈ displacement^2 * pressure_Pa * t_end / 0.05 rtol = 1e-10
        end
    end

    @testset "4. 막힌 압축성 변환기의 질량 보존" begin
        # q = 0이고 dV/dt = F s v이면 d((ρ/ρ₀) V)/dt = 0이다: (ρ/ρ₀)(p) V = (ρ/ρ₀)(p₀) V₀.
        fluid = NuriNetwork.DEFAULT_HYDRAULIC_FLUID
        for (orientation, sign) in ((:positive, 1), (:negative, -1))
            converter = TranslationalHydroMechanicalConverter(; piston_area_m2=5e-4, orientation, compressibility=true,
                initial_position_m=0.1, dead_volume_m3=1e-4, initial_pressure_Pa=2e5)
            network = closed_converter_network(converter, ControlledVelocitySource())
            velocity = -0.5
            pressure_Pa = converter_outputs(network, (velocity,); t_end=0.02)[1]
            position_m = 0.1 + sign * velocity * 0.02
            start_ratio, _ = NuriNetwork.hydraulic_density_ratio(fluid, 2e5, 2e5, 1.4)
            end_ratio, _ = NuriNetwork.hydraulic_density_ratio(fluid, pressure_Pa, 2e5, 1.4)
            @test end_ratio * (1e-4 + 5e-4 * position_m) ≈ start_ratio * (1e-4 + 5e-4 * 0.1) rtol = 1e-9
            # 음 방향이면 같은 속도가 체적을 늘려 압력이 내려간다.
            @test sign * (pressure_Pa - 2e5) > 0
        end
        converter = RotationalHydroMechanicalConverter(; compressibility=true, initial_angle_rad=0.5)
        network = closed_converter_network(converter, ControlledAngularVelocitySource())
        pressure_Pa = converter_outputs(network, (-2.0,))[1]
        start_ratio, _ = NuriNetwork.hydraulic_density_ratio(fluid, 0.0, 0.0, 1.4)
        end_ratio, _ = NuriNetwork.hydraulic_density_ratio(fluid, pressure_Pa, 0.0, 1.4)
        @test end_ratio * (1e-4 + 1.2e-4 * 0.48) ≈ start_ratio * (1e-4 + 1.2e-4 * 0.5) rtol = 1e-9
    end

    @testset "5. 입력 변위" begin
        # 축이 멈춰 있으면 체적 변화 유량이 0이므로 입력 각도가 바뀌어도 압력은 시작값이다.
        converter = RotationalHydroMechanicalConverter(; compressibility=true, rotation_spec=:input_signal,
            initial_pressure_Pa=3e5)
        network = closed_converter_network(converter, ControlledAngularVelocitySource())
        outputs = converter_outputs(network, (0.0, 0.4))
        @test outputs[1] ≈ 3e5 rtol = 1e-12
        # 축이 돌면 체적은 입력 각도로 정하고 체적 변화 유량은 축 속도로 정한다:
        # dp/dt = −(ρ/ρ₀) D s ω/(d(ρ/ρ₀)/dp V(u)). 짧은 시간에서 앞섬 차분과 비교한다.
        converter = TranslationalHydroMechanicalConverter(; compressibility=true, displacement_spec=:input_signal,
            orientation=:negative, dead_volume_m3=1e-4, initial_pressure_Pa=1e5)
        network = closed_converter_network(converter, ControlledVelocitySource())
        t_end = 1e-6
        pressure_Pa = converter_outputs(network, (0.2, 0.3); t_end)[1]
        ratio, slope = NuriNetwork.hydraulic_density_ratio(NuriNetwork.DEFAULT_HYDRAULIC_FLUID, 1e5, 1e5, 1.4)
        # 음 방향: 위치 x = s u = −0.3이므로 V = max(V_dead − S 0.3, V_dead) = V_dead.
        expected_rate = -ratio * 5e-4 * (-1) * 0.2 / (slope * 1e-4)
        @test (pressure_Pa - 1e5) / t_end ≈ expected_rate rtol = 1e-3
    end

    @testset "6. 독립 기준해 (H4, H5)" begin
        for name in ("H4", "H5")
            system = build_hydraulic_system(name)
            reference = hydraulic_reference(name)
            limits = getproperty(HYDRAULIC_REFERENCE_LIMITS, Symbol(name))
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13);
                t_end=HYDRAULIC_END_S, n_steps=HYDRAULIC_STEPS)
            @test hydraulic_relative_error(result.outputs["net"], reference.outputs) <= limits[2][3]
        end
    end

    @testset "7. 사례 파일과 API의 일치" begin
        mktempdir() do directory
            case_path = joinpath(directory, "converters.toml")
            method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
            for (name, components) in (("H4", HYDRAULIC_H4_CASE_COMPONENTS), ("H5", HYDRAULIC_H5_CASE_COMPONENTS))
                inputs = getproperty(HYDRAULIC_INPUTS, Symbol(name))
                write(case_path, converter_case_text("hydraulic_$name", inputs, components))
                expected = simulate(build_hydraulic_system(name), method; t_end=0.2, n_steps=40)
                @test run_case(load_case(case_path)) == expected
            end
            invalid = replace(HYDRAULIC_H4_CASE_COMPONENTS, "V_dead = 2e-5" => "V_dead = 0.0")
            write(case_path, converter_case_text("invalid", HYDRAULIC_INPUTS.H4, invalid))
            @test_throws ArgumentError run_case(load_case(case_path))
            invalid = replace(HYDRAULIC_H5_CASE_COMPONENTS, "rotation_spec = \"input_signal\"" => "rotation_spec = \"given\"")
            write(case_path, converter_case_text("invalid", HYDRAULIC_INPUTS.H5, invalid))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
