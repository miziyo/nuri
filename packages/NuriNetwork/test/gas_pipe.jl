# 기체 관과 기계 변환기 (G)의 매개변수, 부품 야코비안, 층류 마찰과 막힘, 닫힌 관 가열, 변환기 힘 평형과 단열 압축,
# 독립 기준해와 사례 설정을 검증한다. 부품 야코비안 도우미는 gas_basic.jl의 것을 쓴다.

using NuriODE: BDF, NDF, DormandPrince

include(joinpath(REPO, "benchmarks", "gas_pipe_fixtures.jl"))
using .GasPipeFixtures

const GAS_PIPE_EXAMPLE = joinpath(REPO, "examples", "system", "gas_pipe.toml")

function simulate_gas_pipe(system, method_type, t_end; n_steps=GAS_PIPE_STEPS)
    method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    return simulate(system, method; t_end, n_steps)
end

# 입력 없는 망을 풀어 마지막 시각의 출력을 반환한다.
function gas_pipe_final_outputs(network; t_end, n_steps=4)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate_gas_pipe(system, BDF, t_end; n_steps)
    return result.t, result.outputs["net"]
end

# 저장조 (p_A, 293.15 K) → 관 → 유량 센서 → 저장조 (p_B)의 망.
function gas_pipe_between_reservoirs(pipe, inlet_pressure_Pa, outlet_pressure_Pa; area_m2)
    network = PhysicalNetwork()
    inlet = ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=inlet_pressure_Pa, area_m2)
    add_component!(network, "inlet", inlet, "a")
    add_component!(network, "pipe", pipe, "a", "b", "h")
    add_component!(network, "sensor", FlowRateSensorG(), "b", "c")
    outlet = ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=outlet_pressure_Pa, area_m2)
    add_component!(network, "outlet", outlet, "c")
    return network
end

@testset "기체 관과 기계 변환기 (G)" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError PipeG(; length_m=0.0)
        @test_throws ArgumentError PipeG(; area_m2=-1e-4)
        @test_throws ArgumentError PipeG(; hydraulic_diameter_m=0.0)
        @test_throws ArgumentError PipeG(; dynamic_compressibility=false)
        @test_throws ArgumentError PipeG(; initial_temperature_K=0.0)
        @test_throws ArgumentError TranslationalMechanicalConverterG(; interface_area_m2=0.0)
        @test_throws ArgumentError TranslationalMechanicalConverterG(; dead_volume_m3=0.0)
        @test_throws ArgumentError TranslationalMechanicalConverterG(; area_A_m2=0.0)
        @test_throws ArgumentError TranslationalMechanicalConverterG(; initial_displacement_m=-0.01)
        @test_throws ArgumentError TranslationalMechanicalConverterG(; orientation=:sideways)
        @test_throws ArgumentError RotationalMechanicalConverterG(; volume_displacement_m3_rad=0.0)
        @test_throws ArgumentError RotationalMechanicalConverterG(; orientation=:negative, initial_angle_rad=0.1)
        @test_throws ArgumentError RotationalMechanicalConverterG(; environment_spec=:specified,
            environment_pressure_Pa=-1.0)
        # 방향과 반대 부호의 처음 변위도 입력 신호 변위이면 검사하지 않는다.
        @test RotationalMechanicalConverterG(; rotation_spec=:input_signal, initial_angle_rad=-0.1) isa
            RotationalMechanicalConverterG
        # 시작 압력이 기체의 최소 압력 (기본 1 Pa)보다 낮으면 풀기 전에 거부한다.
        network = PhysicalNetwork()
        add_component!(network, "pipe", PipeG(; initial_pressure_Pa=0.5), "a", "b", "h")
        add_component!(network, "cap_a", CapG(), "a")
        add_component!(network, "cap_b", CapG(), "b")
        @test_throws ArgumentError gas_pipe_final_outputs(network; t_end=0.1, n_steps=1)
    end

    @testset "2. 부품 야코비안" begin
        air = NuriNetwork.DEFAULT_GAS
        h(T) = gas_enthalpy(air, T)
        # 관 포트 (p_A, T_A, p_B, T_B, T_H), 포트마다 [ṁ 또는 I, Φ, T_out, p_X, p_X,ch, T_XI], 그리고 Q_H.
        # 막히지 않은 흐름 (p_X ≈ p_node)과 막힌 흐름 (p_X ≈ p_X,ch), 두 방향.
        pipe = PipeG(; length_m=1.0, area_m2=1e-4, hydraulic_diameter_m=0.0113)
        ports = [3e5, 305.0, 2.5e5, 300.0, 310.0]
        states = [2.7e5, 300.0]
        unchoked = [0.02, 6000.0, 299.0, 2.99e5, 1.4e5, 298.0, -0.02, -6000.0, 301.0, 2.51e5, 1.3e5, 299.0, 15.0]
        @test isempty(gas_component_mismatches(pipe, ports, unchoked; states))
        choked = [0.05, 15000.0, 299.0, 2.6e5, 1.4e5, 290.0, -0.05, -15000.0, 301.0, 1.42e5, 1.4e5, 260.0, 15.0]
        @test isempty(gas_component_mismatches(pipe, [3e5, 305.0, 1e5, 300.0, 310.0], choked; states))
        reverse_ports = [2.5e5, 300.0, 3e5, 305.0, 310.0]
        reverse_unchoked = unchoked[[7, 8, 9, 10, 11, 12, 1, 2, 3, 4, 5, 6, 13]]
        @test isempty(gas_component_mismatches(pipe, reverse_ports, reverse_unchoked; states))
        reverse_choked = choked[[7, 8, 9, 10, 11, 12, 1, 2, 3, 4, 5, 6, 13]]
        @test isempty(gas_component_mismatches(pipe, [1e5, 300.0, 3e5, 305.0, 310.0], reverse_choked; states))
        # 관성: 첫 미지수는 관성 압력 I_X이고 ṁ_X는 상태다.
        inertia_pipe = PipeG(; length_m=0.5, area_m2=1e-4, hydraulic_diameter_m=0.0113, fluid_inertia=true)
        inertia_internals = copy(unchoked)
        inertia_internals[1] = 300.0
        inertia_internals[7] = -200.0
        @test isempty(gas_component_mismatches(inertia_pipe, ports, inertia_internals;
            states=[2.7e5, 300.0, 0.02, -0.018]))

        # 변환기 포트 (p_A, T_A, v_R 또는 ω_R, v_C 또는 ω_C, T_H), 내부 [ṁ, Φ, T_out, Q], 상태 (p_I, T_I, d).
        translational = TranslationalMechanicalConverterG(; interface_area_m2=1e-3, area_A_m2=1e-4)
        rotational = RotationalMechanicalConverterG(; volume_displacement_m3_rad=2e-5, area_A_m2=1e-4,
            orientation=:negative, rotation_spec=:input_signal)
        for mass_flow in (2e-3, -2e-3)
            internals = [mass_flow, mass_flow * h(300), 299.0, 5.0]
            converter_ports = [2e5, 305.0, 0.1, -0.05, 310.0]
            @test isempty(gas_component_mismatches(translational, converter_ports, internals;
                states=[2e5, 300.0, 0.01]))
            @test isempty(gas_component_mismatches(rotational, converter_ports, internals; inputs=[-0.2],
                states=[2e5, 300.0]))
        end
    end

    @testset "3. 층류 마찰과 막힘" begin
        # 작은 압력 차 Δp = 10 Pa의 층류: 두 반쪽 관의 마찰 합은 Δp = 64 μ (L + L_add) ṁ/(2 ρ D_h² S)다.
        # 밀도 변화 (Δp/p ≈ 1e-4)와 포트 운동 에너지 때문에 닫힌 식과 1e-4 수준으로 다르다.
        length_m = 1.0
        added_length_m = 0.1
        area_m2 = 1e-4
        diameter_m = 0.0113
        pipe = PipeG(; length_m, area_m2, hydraulic_diameter_m=diameter_m, added_length_m,
            initial_temperature_K=293.15)
        network = gas_pipe_between_reservoirs(pipe, 101335.0, 101325.0; area_m2)
        _, outputs = gas_pipe_final_outputs(network; t_end=1.0)
        density = 101330.0 / (287 * 293.15)
        expected_flow = 10.0 * 2 * density * diameter_m^2 * area_m2 / (64 * 18e-6 * (length_m + added_length_m))
        @test outputs[1, end] ≈ expected_flow rtol = 2e-4

        # 막힌 출구: 출구 저장조 압력을 1e5에서 0.5e5 Pa로 내려도 질량 유량이 그대로다.
        short_pipe(p0) = PipeG(; length_m=0.2, area_m2=1e-4, hydraulic_diameter_m=0.0113, initial_pressure_Pa=p0)
        flows = map((1e5, 0.5e5)) do outlet_pressure_Pa
            network = gas_pipe_between_reservoirs(short_pipe(4e5), 8e5, outlet_pressure_Pa; area_m2=1e-3)
            _, outputs = gas_pipe_final_outputs(network; t_end=0.2)
            outputs[1, end]
        end
        @test flows[1] > 0.1
        # 남은 차이 (2.4e-9)는 0.2 s에 다 끝나지 않은 과도 응답이다.
        @test flows[2] ≈ flows[1] rtol = 1e-8
        # 막히지 않으면 출구 압력에 따라 유량이 바뀐다.
        network = gas_pipe_between_reservoirs(short_pipe(4e5), 8e5, 7e5; area_m2=1e-3)
        _, outputs = gas_pipe_final_outputs(network; t_end=0.2)
        @test outputs[1, end] < 0.9 * flows[1]
    end

    @testset "4. 닫힌 관의 가열" begin
        # 두 포트가 막힌 관에 Q = 50 W: m = p V/(Z R T)는 일정하고 U = m c_v T는 Q t만큼 는다.
        network = PhysicalNetwork()
        pipe = PipeG(; length_m=2.0, area_m2=1e-3, hydraulic_diameter_m=0.0357, initial_pressure_Pa=2e5,
            initial_temperature_K=300)
        add_component!(network, "pipe", pipe, "a", "b", "h")
        add_component!(network, "cap_a", CapG(), "a")
        add_component!(network, "cap_b", CapG(), "b")
        add_component!(network, "heater", HeatFlowRateSource(; heat_flow_W=50), "ground", "h")
        add_component!(network, "sensor", PressureTemperatureSensorG(; temperature=true), "a")
        t, outputs = gas_pipe_final_outputs(network; t_end=2.0)
        mass_kg = 2e5 * 2e-3 / (287 * 300)
        expected_temperature = 300 + 50 * t[end] / (mass_kg * (1000 - 287))
        # 막힌 포트의 절점 온도는 관 온도를 따르지 않는다 (흐름이 없다). 압력은 관 압력과 같다.
        @test outputs[1, end] ≈ 2e5 * expected_temperature / 300 rtol = 1e-10
    end

    @testset "5. 변환기의 힘 평형과 단열 압축" begin
        # 거의 정지한 상태에서 스프링 힘 k x = S (p_I − p_atm)이다. p_I는 포트 압력 센서로 읽는다.
        # 층류 구간의 작은 조임 유량 때문에 p_I는 저장조 압력에 천천히 (시정수 약 6 s) 다가간다.
        network = PhysicalNetwork()
        add_component!(network, "inlet", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=4e5,
            reservoir_temperature_K=320, area_m2=1e-4), "n0")
        add_component!(network, "restriction", LocalRestrictionG(; restriction_type=:fixed,
            restriction_area_m2=1e-5, area_m2=1e-4), "n0", "n1")
        add_component!(network, "converter", TranslationalMechanicalConverterG(; interface_area_m2=1e-3,
            dead_volume_m3=2e-5, area_A_m2=1e-4, initial_pressure_Pa=1e5, initial_temperature_K=320), "n1", "m",
            "ground", "h")
        add_component!(network, "mass", Mass(; mass_kg=0.5), "m")
        add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=5e4), "m", "ground")
        add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=300), "m", "ground")
        add_component!(network, "sensor", TranslationalMotionSensor(), "m", "ground")
        add_component!(network, "pressure_sensor", PressureTemperatureSensorG(), "n1")
        _, outputs = gas_pipe_final_outputs(network; t_end=3.0, n_steps=3)
        @test outputs[2, end] ≈ 1e-3 * (outputs[3, end] - 101325) / 5e4 rtol = 1e-7
        @test outputs[3, end] ≈ 4e5 rtol = 1e-4

        # 막힌 포트의 단열 회전 변환기: ω = 0.1π cos(2πt)이면 θ = 0.05 sin(2πt)이고 p V^γ, T V^(γ−1)이 일정하다.
        network = PhysicalNetwork()
        add_component!(network, "cap", CapG(), "a")
        displacement = 1e-5
        dead_volume = 1e-5
        rotational = RotationalMechanicalConverterG(; volume_displacement_m3_rad=displacement,
            dead_volume_m3=dead_volume, area_A_m2=1e-4, initial_pressure_Pa=1e6, initial_temperature_K=300)
        add_component!(network, "converter", rotational, "a", "sh", "ground", "h")
        add_component!(network, "drive", ControlledAngularVelocitySource(), "sh", "ground")
        add_component!(network, "sensor", PressureTemperatureSensorG(; temperature=true), "a")
        system = BlockSystem()
        add_block!(system, "speed", SineWave(; amplitude=0.1 * pi, bias=0.0, frequency_Hz=1.0, phase_rad=pi / 2))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("speed", 1), ("net", 1))
        result = simulate_gas_pipe(system, BDF, 0.25; n_steps=1)
        gamma = 1000 / (1000 - 287)
        volume_ratio = dead_volume / (dead_volume + displacement * 0.05)
        pressure_Pa = result.outputs["net"][1, end]
        temperature_K = result.outputs["net"][2, end]
        @test pressure_Pa ≈ 1e6 * volume_ratio^gamma rtol = 1e-9
        @test temperature_K ≈ 300 * volume_ratio^(gamma - 1) rtol = 1e-9
    end

    @testset "6. 독립 기준해" begin
        for name in GAS_PIPE_MODELS
            system = build_gas_pipe_system(name)
            reference = gas_pipe_record(name; simscape=false)
            limits = getproperty(GAS_PIPE_REFERENCE_LIMITS, Symbol(name))
            t_end = getproperty(GAS_PIPE_END_S, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_gas_pipe(system, method_type, t_end)
                @test gas_pipe_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "7. 사례 파일과 API의 일치" begin
        expected = simulate_gas_pipe(build_gas_pipe_system("GC1"), BDF, 2.0)
        @test run_case(load_case(GAS_PIPE_EXAMPLE)) == expected

        text = read(GAS_PIPE_EXAMPLE, String)
        mktempdir() do directory
            case_path = joinpath(directory, "pipe.toml")
            write(case_path, replace(text, "interface_area = 1e-3" => "interface_area = 0.0"))
            @test_throws ArgumentError run_case(load_case(case_path))
            write(case_path, replace(text, "rotation_spec = \"input_signal\"" => "rotation_spec = \"velocity\""))
            @test_throws ArgumentError run_case(load_case(case_path))
            pipe_component = """
            [[block.component]]
            name = "pipe"
            type = "pipe_g"
            nodes = ["n2", "n3", "hp"]
            length = 1.0
            area = 1e-4
            Dh = 0.0113
            dynamic_compressibility = false

            [[connection]]"""
            write(case_path, replace(text, "[[connection]]" => pipe_component; count=1))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
