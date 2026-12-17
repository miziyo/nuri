# 습공기 관 Pipe (MA)와 기계 변환기 두 개 (작업 059f)를 검증한다:
# 닫힌 변환기의 질량 보존, 상수 모드와 S 포트의 일치, 벽 응결, 매개변수 검사, 야코비안, 독립 기준해 MA6·MA7, 사례 파일.
# moist_air_basic.jl의 도우미 (simulate_moist_air, moist_air_outputs, MoistAirBasicFixtures)와
# gas_basic.jl의 gas_component_mismatches를 쓴다.

import NuriNetwork: component_states

# 습공기 관 하나: 지정 압력 저장조 (305 K, RH 0.9) → 관 (2 m) → 대기 저장조. 벽은 온도 원천 280 K.
# `source_port = true`이면 관의 S 포트에 상수 Moisture Source를 잇고, 아니면 관의 상수 모드를 쓴다.
function moist_air_single_pipe(; wall_condensation=false, source=:none, source_port=false)
    network = PhysicalNetwork()
    add_component!(network, "properties", MoistAirPropertiesMA(), "n0")
    inlet = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=1.05e5, temperature_spec=:specified,
        reservoir_temperature_K=305.0, humidity_spec=:relative_humidity, humidity_value=0.9, area_m2=1e-3)
    add_component!(network, "inlet", inlet, "n0")
    geometry = (length_m=2, area_m2=1e-3, hydraulic_diameter_m=0.0357, wall_condensation,
        initial_pressure_Pa=101325, initial_temperature_K=300.0, humidity_spec=:relative_humidity,
        initial_humidity=0.6)
    settings = (moisture_mass_flow_kg_s=2e-5, moisture_temperature_spec=:specified, moisture_temperature_K=320.0)
    if source_port
        pipe = PipeMA(; geometry..., moisture_trace_gas_source=:controlled)
        add_component!(network, "pipe", pipe, "n0", "n1", "h", "s")
        moisture = MoistureSourceMA(; source_type=:constant, temperature_spec=:specified,
            moisture_mass_flow_kg_s=2e-5, moisture_temperature_K=320.0)
        add_component!(network, "moisture_source", moisture, "s")
    elseif source === :constant
        add_component!(network, "pipe", PipeMA(; geometry..., moisture_trace_gas_source=:constant, settings...),
            "n0", "n1", "h")
    else
        add_component!(network, "pipe", PipeMA(; geometry...), "n0", "n1", "h")
    end
    add_component!(network, "wall", TemperatureSource(; temperature_K=280.0), "h")
    add_component!(network, "outlet", ReservoirMA(; area_m2=1e-3), "n1")
    return network
end

# 포트 A를 막은 닫힌 병진 변환기 (단열): 질량 1 kg, 스프링 2e4 N/m, 위치 센서. 시작 압력 2e5 Pa가 피스톤을 민다.
# 팽창하면 온도가 278 K까지 내려간다. RH 0.1에서 시작해 응결이 없다 (RH 0.3이면 포화되어 응결한다).
function moist_air_closed_converter()
    network = PhysicalNetwork()
    add_component!(network, "properties", MoistAirPropertiesMA(), "n1")
    add_component!(network, "cap", CapMA(), "n1")
    converter = TranslationalMechanicalConverterMA(; interface_area_m2=1e-3, dead_volume_m3=2e-5, area_A_m2=1e-4,
        initial_displacement_m=0.01, initial_pressure_Pa=2e5, initial_temperature_K=300,
        humidity_spec=:relative_humidity, initial_humidity=0.1)
    add_component!(network, "converter", converter, "n1", "m1", "ground", "h")
    add_component!(network, "mass", Mass(; mass_kg=1), "m1")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=2e4), "m1", "ground")
    add_component!(network, "sensor", TranslationalMotionSensor(; initial_position_m=0.01), "m1", "ground")
    return network
end

@testset "습공기 관과 기계 변환기 (MA)" begin
    air = DEFAULT_MOIST_AIR

    @testset "1. 닫힌 변환기의 질량과 수증기 보존" begin
        t, outputs = moist_air_outputs(moist_air_closed_converter(); t_end=0.2, n_steps=8, rtol=1e-12,
            atol=1e-15)
        # 출력: 변환기 (W, F 9개 = p, T, RH, x_w, …), 센서 (속도, 위치).
        function contents(column)
            p = outputs[2, column]
            T = outputs[3, column]
            x_w = outputs[5, column]
            displacement_m = outputs[12, column]
            volume_m3 = 2e-5 + 1e-3 * displacement_m
            mass = p * volume_m3 / (moist_air_gas_constant(air, x_w) * T)
            return mass, x_w * mass
        end
        mass_0, vapor_0 = contents(1)
        # 피스톤이 움직였다 (체적이 바뀐다).
        @test maximum(abs, outputs[12, :] .- 0.01) > 1e-3
        @test maximum(abs, outputs[1, :]) == 0
        for column in 2:size(outputs, 2)
            mass, vapor = contents(column)
            @test mass ≈ mass_0 rtol = 1e-9
            @test vapor ≈ vapor_0 rtol = 1e-9
        end
    end

    @testset "2. 관의 상수 모드와 S 포트의 일치" begin
        _, internal = moist_air_outputs(moist_air_single_pipe(; source=:constant); t_end=0.5, n_steps=4)
        _, port = moist_air_outputs(moist_air_single_pipe(; source_port=true); t_end=0.5, n_steps=4)
        @test port ≈ internal rtol = 1e-10
        # 원천이 관 안 습도를 올린다.
        _, plain = moist_air_outputs(moist_air_single_pipe(); t_end=0.5, n_steps=4)
        @test internal[5, end] > plain[5, end]
    end

    @testset "3. 벽 응결" begin
        # 280 K 벽은 들어오는 습공기 (305 K, RH 0.9)의 이슬점보다 차다. 벽 응결이 있으면 W가 크고 관 안 습도가 낮다.
        _, dry_wall = moist_air_outputs(moist_air_single_pipe(); t_end=0.5, n_steps=4)
        _, wet_wall = moist_air_outputs(moist_air_single_pipe(; wall_condensation=true); t_end=0.5, n_steps=4)
        @test wet_wall[1, end] > dry_wall[1, end] + 1e-6
        @test wet_wall[5, end] < dry_wall[5, end]
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError PipeMA(; length_m=0)
        @test_throws ArgumentError PipeMA(; hydraulic_diameter_m=-1)
        @test_throws ArgumentError PipeMA(; added_length_m=-0.1)
        @test_throws ArgumentError PipeMA(; turbulent_reynolds=1000)
        @test_throws ArgumentError PipeMA(; wall_condensation=1)
        @test_throws ArgumentError PipeMA(; moisture_trace_gas_source=:variable)
        @test_throws ArgumentError TranslationalMechanicalConverterMA(; orientation=:up)
        @test_throws ArgumentError TranslationalMechanicalConverterMA(; initial_displacement_m=-0.01)
        @test_throws ArgumentError RotationalMechanicalConverterMA(; volume_displacement_m3_rad=0)
        @test_throws ArgumentError RotationalMechanicalConverterMA(; environment_spec=:vacuum)
        @test_throws ArgumentError RotationalMechanicalConverterMA(; initial_pressure_Pa=0)
        # 포트, 내부 미지수, 상태, 입력 개수.
        @test length(port_domains(PipeMA())) == 7
        @test length(port_domains(PipeMA(; moisture_trace_gas_source=:controlled))) == 9
        @test component_internals(PipeMA()) == 13
        @test component_internals(PipeMA(; moisture_trace_gas_source=:controlled)) == 15
        @test length(port_domains(TranslationalMechanicalConverterMA())) == 6
        @test length(port_domains(RotationalMechanicalConverterMA(; moisture_trace_gas_source=:controlled))) == 8
        @test component_inputs(RotationalMechanicalConverterMA(; rotation_spec=:input_signal)) == 1
        @test component_states(RotationalMechanicalConverterMA(; rotation_spec=:input_signal)) == 3
        @test component_states(TranslationalMechanicalConverterMA()) == 4
    end

    @testset "5. 야코비안" begin
        # 관: 포트 (p, T, x_w) A, B와 벽 온도. 내부 미지수는 포트마다 [ṁ, Φ, ṁ_w, p_X, p_ch, T_XI], Q_H, [Φ_S, ṁ_w,S].
        ports = [1.03e5, 303.1, 0.0123, 1.01e5, 298.7, 0.0118, 284.3]
        for flow in (2.3e-3, -1.7e-3)
            port_a = [flow, 712.0, 2.8e-5, 1.024e5, 6.1e4, 301.6]
            port_b = [-0.9 * flow, -650.0, -2.5e-5, 1.012e5, 6.0e4, 300.8]
            internals = [port_a; port_b; -37.0]
            pipe = PipeMA(; length_m=3, area_m2=1e-3, hydraulic_diameter_m=0.0357, wall_condensation=true)
            states = [1.019e5, 301.2, 0.0121]
            @test isempty(gas_component_mismatches(pipe, ports, internals; states))
            source_pipe = PipeMA(; length_m=3, area_m2=1e-3, hydraulic_diameter_m=0.0357,
                moisture_trace_gas_source=:controlled)
            @test isempty(gas_component_mismatches(source_pipe, [ports; 302.4; 0.0115], [internals; 4.1; 2.2e-6];
                states))
        end
        # 변환기: 포트 A (p, T, x_w), R, C 속도, 벽 온도. 내부 미지수 [ṁ_A, Φ_A, ṁ_w,A, Q_H], [Φ_S, ṁ_w,S].
        ports = [1.21e5, 304.2, 0.0101, 0.37, -0.05, 301.9]
        internals = [1.3e-4, 39.0, 1.4e-6, -2.1]
        converter = TranslationalMechanicalConverterMA(; interface_area_m2=1e-3, dead_volume_m3=2e-5, area_A_m2=1e-4,
            initial_displacement_m=0.01)
        @test isempty(gas_component_mismatches(converter, ports, internals; states=[1.2e5, 302.1, 0.0102, 0.013]))
        rotational = RotationalMechanicalConverterMA(; volume_displacement_m3_rad=2e-5, dead_volume_m3=5e-5,
            area_A_m2=1e-4, orientation=:negative, rotation_spec=:input_signal, environment_spec=:specified,
            environment_pressure_Pa=1.5e5, moisture_trace_gas_source=:controlled)
        @test isempty(gas_component_mismatches(rotational, [ports; 299.5; 0.0097], [internals; 3.2; 1.1e-6];
            states=[1.2e5, 302.1, 0.0102], inputs=[-0.7]))
    end

    @testset "6. 독립 기준해 MA6, MA7" begin
        for name in ("MA6", "MA7")
            system = build_moist_air_pipe_system(name)
            reference = moist_air_basic_record(name; simscape=false)
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_moist_air(system, method_type, 4.0)
                outputs = result.outputs["net"]
                @test moist_air_basic_relative_error(outputs, reference.outputs) <=
                    MOIST_AIR_PIPE_REFERENCE_LIMITS[name][i][3]
            end
        end
    end

    @testset "7. 사례 파일과 API의 일치" begin
        for (file, name) in (("moist_air_pipe.toml", "MA6"), ("moist_air_converters.toml", "MA7"))
            example_path = joinpath(REPO, "examples", "system", file)
            expected = simulate_moist_air(build_moist_air_pipe_system(name), BDF, 4.0)
            @test run_case(load_case(example_path)) == expected
        end
        mktempdir() do directory
            text = read(joinpath(REPO, "examples", "system", "moist_air_pipe.toml"), String)
            case_path = joinpath(directory, "moist_air_pipe.toml")
            write(case_path, replace(text, "wall_condensation = true" => "wall_condensation = 1"))
            @test_throws ArgumentError run_case(load_case(case_path))
            text = read(joinpath(REPO, "examples", "system", "moist_air_converters.toml"), String)
            case_path = joinpath(directory, "moist_air_converters.toml")
            write(case_path, replace(text, "mech_orientation = \"negative\"" => "mech_orientation = \"up\""))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
