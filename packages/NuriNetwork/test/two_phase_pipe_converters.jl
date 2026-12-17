# 2상 유체 관과 기계 변환기 (작업 059h)를 검증한다: 닫힌 변환기의 등엔트로피 변화, 관의 정상 흐름 보존,
# 마찰과 열전달 식의 극한, 매개변수 검사, 야코비안, 독립 기준해 TP6과 TP7, 사례 파일.
# two_phase_basic.jl이 먼저 실행되어 TwoPhaseBasicFixtures와 도우미 (two_phase_outputs, simulate_two_phase)를 정의한다.
# 부품 야코비안 도우미 gas_component_mismatches는 gas_basic.jl의 것을 쓴다.

import NuriNetwork: component_internals, component_inputs, component_states, port_domains,
    two_phase_pipe_friction, two_phase_pipe_heat_coefficient

# 포트 A를 막은 닫힌 병진 변환기 (단열): 질량 1 kg, 스프링 2e4 N/m. 시작 압력 3e5 Pa (건도 0.5)가 피스톤을 민다.
# 출력: 절점 (p, u), 절점 비체적 v, 질량 속도와 위치.
function two_phase_closed_converter()
    network = PhysicalNetwork()
    add_component!(network, "properties", TwoPhaseFluidProperties2P(), "n1")
    add_component!(network, "cap", Cap2P(), "n1")
    converter = TranslationalMechanicalConverter2P(; interface_area_m2=1e-3, dead_volume_m3=2e-4, area_A_m2=1e-4,
        initial_displacement_m=0.01, energy_spec=:quality, initial_pressure_Pa=3e5, initial_quality=0.5)
    add_component!(network, "converter", converter, "n1", "m1", "ground", "h")
    add_component!(network, "mass", Mass(; mass_kg=1), "m1")
    add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=2e4), "m1", "ground")
    add_component!(network, "energy_sensor", PressureInternalEnergySensor2P(; internal_energy=true), "n1")
    sensor = ThermodynamicPropertiesSensor2P(; density=false, specific_volume=true)
    add_component!(network, "volume_sensor", sensor, "n1")
    add_component!(network, "motion_sensor", TranslationalMotionSensor(; initial_position_m=0.01), "m1", "ground")
    return network
end

# 정상 흐름 관 (단열): 저장조 (2.05e5 Pa, 건도 0.5) → 유량 센서 → 관 (3 m, 관성) → 유량 센서 → 저장조 (2e5 Pa, 건도 0.5).
function two_phase_steady_pipe()
    area_m2 = 3e-4
    network = PhysicalNetwork()
    add_component!(network, "properties", TwoPhaseFluidProperties2P(), "a")
    add_component!(network, "inlet", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=2.05e5,
        energy_spec=:quality, reservoir_quality=0.5, area_m2), "a")
    add_component!(network, "sensor_in", FlowRateSensor2P(), "a", "b")
    pipe = Pipe2P(; length_m=3.0, area_m2, hydraulic_diameter_m=0.0195, fluid_inertia=true, energy_spec=:quality,
        initial_pressure_Pa=2e5, initial_quality=0.5)
    add_component!(network, "pipe", pipe, "b", "c", "h")
    add_component!(network, "sensor_out", FlowRateSensor2P(), "c", "d")
    add_component!(network, "outlet", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=2e5,
        energy_spec=:quality, reservoir_quality=0.5, area_m2), "d")
    return network
end

@testset "059h. 2상 유체 관과 기계 변환기" begin
    fluid = DEFAULT_TWO_PHASE_FLUID

    @testset "1. 닫힌 변환기의 에너지 보존" begin
        # 막힌 단열 체적과 마찰 없는 질량-스프링: m u_I + ½ M v² + ½ k (x − x₀)² + p_atm V가 일정하다.
        # 막힌 포트의 대류 식 (ṁ = 0, Φ = 0)은 절점 상태가 ht_in = ht_I를 만족하게 하므로
        # u_I = u + p v − p V/m (u, v는 절점 값)이다. 질량은 m = V_ref ρ_c(0)으로 일정하다.
        _, outputs = two_phase_outputs(two_phase_closed_converter(); t_end=0.2, n_steps=8, rtol=1e-12, atol=1e-15)
        initial_density = NuriNetwork.two_phase_initial_volume_states(fluid, 3e5, :quality, 0.5)[3]
        fluid_mass = (2e-4 + 1e-3 * 0.01) * initial_density
        function total_energy(column)
            pressure_Pa = outputs[1, column]
            node_energy = outputs[2, column]
            node_volume = outputs[3, column]
            velocity = outputs[4, column]
            position = outputs[5, column]
            volume_m3 = 2e-4 + 1e-3 * position
            inner_energy = node_energy + pressure_Pa * node_volume - pressure_Pa * volume_m3 / fluid_mass
            return fluid_mass * inner_energy + velocity^2 / 2 + 2e4 * (position - 0.01)^2 / 2 +
                fluid.atmospheric_pressure_Pa * volume_m3
        end
        # 피스톤이 움직였다 (체적이 바뀐다).
        @test maximum(abs, outputs[5, :] .- 0.01) > 1e-3
        energy_0 = total_energy(1)
        for column in 2:size(outputs, 2)
            @test total_energy(column) ≈ energy_0 rtol = 1e-9
        end
    end

    @testset "2. 관의 정상 흐름 보존" begin
        # 2 s 뒤 정상 상태: 들어오는 유량·에너지 유량과 나가는 유량·에너지 유량이 같다 (단열, 열 포트 비움).
        _, outputs = two_phase_outputs(two_phase_steady_pipe(); t_end=3.0, n_steps=6)
        @test outputs[1, end] > 1e-3
        @test outputs[3, end] ≈ outputs[1, end] rtol = 1e-6
        @test outputs[4, end] ≈ outputs[2, end] rtol = 1e-6
    end

    @testset "3. 마찰과 열전달 식의 극한" begin
        pipe = Pipe2P(; length_m=3.0, area_m2=3e-4, hydraulic_diameter_m=0.0195, added_length_m=0.2)
        volume_per_mass = 0.4
        viscosity = 2e-5
        effective_length_m = 3.2
        # 층류 (Re < 2000): Δp = ṁ (V/m) μ f_s L_eff/(4 D² S).
        mass_flow = 1e-5
        laminar = mass_flow * volume_per_mass * viscosity * 64 * effective_length_m / (4 * 0.0195^2 * 3e-4)
        @test two_phase_pipe_friction(pipe, mass_flow, volume_per_mass, viscosity) ≈ laminar rtol = 1e-14
        # 난류 (Re > 4000): Δp = ṁ |ṁ| (V/m) f L_eff/(4 D S²), f = Haaland.
        mass_flow = -0.05
        reynolds = 0.05 * 0.0195 / (3e-4 * viscosity)
        friction_factor = 1 / (-1.8 * log10(6.9 / reynolds + (15e-6 / 0.0195 / 3.7)^1.11))^2
        turbulent = -0.05^2 * volume_per_mass * friction_factor * effective_length_m / (4 * 0.0195 * 3e-4^2)
        @test two_phase_pipe_friction(pipe, mass_flow, volume_per_mass, viscosity) ≈ turbulent rtol = 1e-12
        # 액체 (ũ < 0)와 유량 0: h_c = Nu_lam k/D_h (단상 층류).
        pressure_Pa = 2e5
        unorm = -0.3
        specific_volume = NuriNetwork.two_phase_specific_volume(fluid, unorm, pressure_Pa)
        conductivity = NuriNetwork.two_phase_bilinear_nearest(fluid.unorm, fluid.pressures_Pa, fluid.conductivity_W_mK,
            unorm, pressure_Pa)
        coefficient = two_phase_pipe_heat_coefficient(pipe, 0.0, pressure_Pa, unorm, specific_volume)
        @test coefficient ≈ 3.66 * conductivity / 0.0195 rtol = 1e-14
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError Pipe2P(; length_m=0)
        @test_throws ArgumentError Pipe2P(; hydraulic_diameter_m=-1)
        @test_throws ArgumentError Pipe2P(; added_length_m=-0.1)
        @test_throws ArgumentError Pipe2P(; laminar_reynolds=1)
        @test_throws ArgumentError Pipe2P(; turbulent_reynolds=1000)
        @test_throws ArgumentError Pipe2P(; fluid_inertia=1)
        @test_throws ArgumentError Pipe2P(; energy_spec=:quality, initial_quality=1.2)
        @test_throws ArgumentError Pipe2P(; time_constant_s=0)
        @test_throws ArgumentError TranslationalMechanicalConverter2P(; orientation=:up)
        @test_throws ArgumentError TranslationalMechanicalConverter2P(; initial_displacement_m=-0.01)
        @test_throws ArgumentError TranslationalMechanicalConverter2P(; displacement_spec=:input_signal,
            initial_displacement_m=-1.0, interface_area_m2=1e-3, dead_volume_m3=1e-4)
        @test_throws ArgumentError RotationalMechanicalConverter2P(; volume_displacement_m3_rad=0)
        @test_throws ArgumentError RotationalMechanicalConverter2P(; environment_spec=:vacuum)
        @test_throws ArgumentError RotationalMechanicalConverter2P(; initial_pressure_Pa=0)
        @test_throws ArgumentError RotationalMechanicalConverter2P(; energy_spec=:void_fraction,
            initial_void_fraction=-0.1)
        # 포트, 내부 미지수, 상태, 입력 개수.
        @test length(port_domains(Pipe2P())) == 5
        @test component_internals(Pipe2P()) == 7
        @test component_states(Pipe2P()) == 3
        @test component_states(Pipe2P(; fluid_inertia=true)) == 5
        @test length(port_domains(TranslationalMechanicalConverter2P())) == 5
        @test component_internals(RotationalMechanicalConverter2P()) == 3
        @test component_inputs(RotationalMechanicalConverter2P(; rotation_spec=:input_signal)) == 1
        @test component_states(RotationalMechanicalConverter2P(; rotation_spec=:input_signal)) == 3
        @test component_states(TranslationalMechanicalConverter2P()) == 4
    end

    @testset "5. 야코비안" begin
        # 관: 포트 (p, u) A, B와 벽 온도. 내부 미지수는 포트마다 [ṁ (관성이면 I), Φ, u_X], 마지막에 Q_H.
        ports = [2.03e5, 1.42e6, 1.98e5, 1.31e6, 410.0]
        states = [2.01e5, 1.38e6, 2.7]
        for flow in (2.3e-2, -1.7e-2)
            internals = [flow, flow * 1.5e6, 1.40e6, -0.9 * flow, -0.9 * flow * 1.4e6, 1.36e6, 830.0]
            pipe = Pipe2P(; length_m=3, area_m2=3e-4, hydraulic_diameter_m=0.0195)
            @test isempty(gas_component_mismatches(pipe, ports, internals; states))
            inertia_pipe = Pipe2P(; length_m=3, area_m2=3e-4, hydraulic_diameter_m=0.0195, fluid_inertia=true)
            inertia_internals = [120.0, flow * 1.5e6, 1.40e6, -80.0, -0.9 * flow * 1.4e6, 1.36e6, 830.0]
            @test isempty(gas_component_mismatches(inertia_pipe, ports, inertia_internals;
                states=[states; flow; -0.9 * flow]))
        end
        # 변환기: 포트 A (p, u), R, C 속도, 벽 온도. 내부 미지수 [ṁ_A, Φ_A, Q_H].
        ports = [2.1e5, 1.45e6, 0.37, -0.05, 401.0]
        for flow in (1.3e-3, -1.1e-3)
            internals = [flow, flow * 1.5e6, -2.1]
            converter = TranslationalMechanicalConverter2P(; interface_area_m2=1e-3, dead_volume_m3=2e-4,
                area_A_m2=1e-4, initial_displacement_m=0.01)
            @test isempty(gas_component_mismatches(converter, ports, internals; states=[2.1e5, 1.44e6, 2.4, 0.013]))
            rotational = RotationalMechanicalConverter2P(; volume_displacement_m3_rad=2e-5, dead_volume_m3=5e-5,
                area_A_m2=1e-4, orientation=:negative, rotation_spec=:input_signal, initial_angle_rad=-1.0,
                environment_spec=:specified, environment_pressure_Pa=1.5e5)
            @test isempty(gas_component_mismatches(rotational, ports, internals; states=[2.1e5, 1.44e6, 2.4],
                inputs=[-0.7]))
        end
    end

    @testset "6. 독립 기준해 TP6, TP7" begin
        for name in ("TP6", "TP7")
            system = build_two_phase_basic_system(name)
            reference = two_phase_basic_record(name; simscape=false)
            limits = getproperty(TWO_PHASE_PIPE_REFERENCE_LIMITS, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_two_phase(system, method_type, getproperty(TWO_PHASE_BASIC_END_S, Symbol(name)))
                @test two_phase_basic_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "7. 사례 파일과 API의 일치" begin
        # 관 예제는 관성이 꺼져 있다. 사례 파일에서 관성을 켜면 TP6과 같은 망이다.
        function run_example(file, replacement)
            text = read(joinpath(REPO, "examples", "system", file), String)
            return mktempdir() do directory
                case_path = joinpath(directory, file)
                write(case_path, replace(text, replacement))
                return run_case(load_case(case_path))
            end
        end
        expected = simulate_two_phase(build_two_phase_basic_system("TP6"), BDF, 4.0; rtol=1e-12, atol=1e-15)
        @test run_example("two_phase_pipe.toml", "inertia = false" => "inertia = true") == expected
        expected = simulate_two_phase(build_two_phase_basic_system("TP7"), BDF, 4.0; rtol=1e-12, atol=1e-15)
        @test run_case(load_case(joinpath(REPO, "examples", "system", "two_phase_converters.toml"))) == expected
        mktempdir() do directory
            text = read(joinpath(REPO, "examples", "system", "two_phase_pipe.toml"), String)
            case_path = joinpath(directory, "two_phase_pipe.toml")
            write(case_path, replace(text, "inertia = false" => "inertia = 1"))
            @test_throws ArgumentError run_case(load_case(case_path))
            text = read(joinpath(REPO, "examples", "system", "two_phase_converters.toml"), String)
            case_path = joinpath(directory, "two_phase_converters.toml")
            write(case_path, replace(text, "mech_orientation = \"negative\"" => "mech_orientation = \"up\""))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end

    @testset "8. 관성이 있는 관의 우변 구조" begin
        # bench_system_speed.jl의 구조 검사는 예제의 상태를 ±0.37쯤 흔든다. 관성이 있으면 질량 유량이 상태라서
        # 임계 유량 (TP6에서 약 0.11 kg/s)을 넘어 해가 없는 점이 나온다. 그래서 TP6은 해가 있는 폭으로 여기서 검사한다.
        rhs, start = NuriSystem.prepare_simulation(build_two_phase_basic_system("TP6"))
        rhs(similar(start), start, 0.0)
        system = build_two_phase_basic_system("TP6")
        pattern = NuriSystem.system_jacobian_pattern(system, rhs.groups, rhs.ranges, rhs.input_sources)
        base_rate = similar(start)
        trial_rate = similar(start)
        for (flow_a, flow_b) in ((0.02, -0.015), (-0.03, 0.025), (0.05, -0.05))
            point = copy(start)
            point[1] += 500.0
            point[7] = flow_a
            point[8] = flow_b
            rhs(base_rate, point, 0.0)
            scale = maximum(abs, base_rate)
            for column in eachindex(point)
                original = point[column]
                state_scale = max(1.0, abs(original))
                step = sqrt(eps(Float64)) * state_scale
                point[column] += step
                rhs(trial_rate, point, 0.0)
                point[column] = original
                threshold = 1e-8 * scale / state_scale
                missing_rows = [row for row in eachindex(point)
                    if abs(trial_rate[row] - base_rate[row]) / step > threshold && iszero(pattern[row, column])]
                @test isempty(missing_rows)
            end
        end
    end
end
