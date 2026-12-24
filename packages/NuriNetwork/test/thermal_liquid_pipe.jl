# 열액체 관과 기계 변환기의 매개변수, 마찰과 벽 대류 식, 야코비안, 변환기의 힘 평형, 기준해와 사례 설정을 검증한다.

using NuriODE: BDF, NDF
import NuriNetwork: tl_pipe_friction, pipe_heat_flow, tl_dynamic_viscosity, tl_conductivity, tl_density,
    tl_internal_energy, tl_bulk_modulus, tl_expansion, tl_specific_heat,
    assemble_network!, NetworkPoint, DEFAULT_THERMAL_LIQUID

include(joinpath(REPO, "benchmarks", "thermal_liquid_pipe_fixtures.jl"))
using .ThermalLiquidPipeFixtures

# 해석 야코비안과 중심 차분 야코비안을 비교해 어긋난 항목 수를 반환한다.
# 미지수와 상태를 scale만큼 흔들어 여러 흐름 영역을 지난다. 차분 잡음 때문에 059a의 검사와 같은 허용 범위를 쓴다.
function pipe_jacobian_mismatch_count(network, inputs, scale)
    block = NetworkBlock(network)
    N = block.unknowns
    z = copy(block.initial_algebraic)
    for k in 1:N
        z[k] *= 1 + 0.003 * sin(3k)
        z[k] += scale * cos(k)
    end
    x = block.initial .* 1.01 .+ scale .* sin.(1:length(block.initial))
    residual = zeros(N)
    jacobian = zeros(N, N)
    assemble_network!(residual, jacobian, block, NetworkPoint(z, x, inputs, 0.2), block.initial_modes)
    difference_jacobian = zeros(N, N)
    scratch = zeros(N, N)
    for k in 1:N
        h = 1e-8 * max(1.0, abs(z[k]))
        z_plus = copy(z)
        z_plus[k] += h
        z_minus = copy(z)
        z_minus[k] -= h
        residual_plus = zeros(N)
        residual_minus = zeros(N)
        assemble_network!(residual_plus, scratch, block, NetworkPoint(z_plus, x, inputs, 0.2), block.initial_modes)
        assemble_network!(residual_minus, scratch, block, NetworkPoint(z_minus, x, inputs, 0.2), block.initial_modes)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale)
    return count(abs.(jacobian - difference_jacobian) .> allowed)
end

# 망에 기본 물을 넣은 관 (마찰, 대류 식 시험용).
function pipe_with_water(; keywords...)
    network = PhysicalNetwork()
    add_component!(network, "pipe", PipeTL(; keywords...), "a", "b", "h")
    block = NetworkBlock(network)
    return block.components[1]
end

const THERMAL_LIQUID_PIPE_EXAMPLE = joinpath(REPO, "examples", "system", "thermal_liquid_pipe.toml")

@testset "열액체 관과 기계 변환기 (TL)" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError PipeTL(; length_m=0)
        @test_throws ArgumentError PipeTL(; area_m2=-1e-4)
        @test_throws ArgumentError PipeTL(; added_length_m=-0.1)
        @test_throws ArgumentError PipeTL(; roughness_m=0)
        @test_throws ArgumentError PipeTL(; laminar_reynolds=3000, turbulent_reynolds=2500)
        @test_throws ArgumentError PipeTL(; laminar_nusselt=0)
        @test_throws ArgumentError PipeTL(; dynamic_compressibility=1)
        @test_throws ArgumentError TranslationalMechanicalConverterTL(; interface_area_m2=0)
        @test_throws ArgumentError TranslationalMechanicalConverterTL(; dead_volume_m3=0)
        @test_throws ArgumentError TranslationalMechanicalConverterTL(; orientation=:negative, initial_displacement_m=0.01)
        @test_throws ArgumentError TranslationalMechanicalConverterTL(; dynamic_compressibility=1)
        @test_throws ArgumentError TranslationalMechanicalConverterTL(; environment_spec=:vacuum)
        @test_throws ArgumentError RotationalMechanicalConverterTL(; area_m2=0)
        @test_throws ArgumentError RotationalMechanicalConverterTL(; rotation_spec=:velocity)

        # 시작 압력이 표의 최소 압력보다 낮으면 망을 만들 때 거부한다.
        network = PhysicalNetwork()
        add_component!(network, "pipe", PipeTL(; initial_pressure_Pa=100), "a", "b", "h")
        @test_throws ArgumentError NetworkBlock(network)
        @test_throws ArgumentError begin
            network = PhysicalNetwork()
            add_component!(network, "converter", TranslationalMechanicalConverterTL(; initial_pressure_Pa=100),
                "a", "r", "ground", "h")
            NetworkBlock(network)
        end
    end

    @testset "2. 벽 마찰의 닫힌 식" begin
        pipe = pipe_with_water(; length_m=10, area_m2=1e-4, hydraulic_diameter_m=0.0113, roughness_m=5e-5)
        density = 990.0
        viscosity = 6e-4
        length_m = 5.25
        diameter = 0.0113
        area = 1e-4
        # 층류 (Re = 1000): Δp = ṁ μ f_s L/(2 ρ D_h² S).
        laminar_flow = 1000 * area * viscosity / diameter
        loss, _ = tl_pipe_friction(pipe, laminar_flow, density, viscosity, length_m)
        @test loss ≈ laminar_flow * viscosity * 64 * length_m / (2 * density * diameter^2 * area) rtol = 1e-14
        # 난류 (Re = 2e4, 역방향): Δp = ṁ|ṁ| f L/(2 ρ D_h S²), Haaland f.
        turbulent_flow = -2e4 * area * viscosity / diameter
        friction_factor = 1 / (-1.8 * log10(6.9 / 2e4 + (5e-5 / diameter / 3.7)^1.11))^2
        loss, _ = tl_pipe_friction(pipe, turbulent_flow, density, viscosity, length_m)
        expected = turbulent_flow * abs(turbulent_flow) * friction_factor * length_m / (2 * density * diameter * area^2)
        @test loss ≈ expected rtol = 1e-13
        # 기울기를 층류, 이음, 난류 구간에서 중심 차분과 비교한다.
        for reynolds in (500.0, 2100.0, 3000.0, 3900.0, 1e4, -2500.0)
            flow = reynolds * area * viscosity / diameter
            _, slope = tl_pipe_friction(pipe, flow, density, viscosity, length_m)
            h = 1e-7 * abs(flow)
            plus, _ = tl_pipe_friction(pipe, flow + h, density, viscosity, length_m)
            minus, _ = tl_pipe_friction(pipe, flow - h, density, viscosity, length_m)
            @test slope ≈ (plus - minus) / (2h) rtol = 1e-6
        end
    end

    @testset "3. 벽 열전달의 편미분" begin
        pipe = pipe_with_water(; length_m=10, area_m2=1e-4, hydraulic_diameter_m=0.0113, roughness_m=5e-5)
        pressure = 2e5
        temperature = 320.0
        viscosity = tl_dynamic_viscosity(pipe.fluid, temperature, pressure).value
        flow_per_reynolds = 1e-4 * viscosity / 0.0113
        # Re_avg가 이음 구간 (±20), 층류, Gnielinski 이음, 난류, NTU 상한 (작은 유량)을 지나는 점.
        for average_reynolds in (-15.0, 5.0, 300.0, -1500.0, 3000.0, 8000.0, -2e4)
            flow_a = average_reynolds * flow_per_reynolds * 1.1
            flow_b = -average_reynolds * flow_per_reynolds * 0.9
            arguments = [flow_a, flow_b, 340.0, 305.0, 300.0]
            result = pipe_heat_flow(pipe, arguments..., pressure, temperature)
            for k in 1:5
                h = k <= 2 ? 1e-6 * max(abs(arguments[k]), 1e-6) : 1e-5
                plus = copy(arguments)
                plus[k] += h
                minus = copy(arguments)
                minus[k] -= h
                difference = (pipe_heat_flow(pipe, plus..., pressure, temperature)[1] -
                    pipe_heat_flow(pipe, minus..., pressure, temperature)[1]) / (2h)
                @test result[k + 1] ≈ difference rtol = 1e-5 atol = 1e-9 * abs(result[1]) / h
            end
        end
        # 흐름이 없으면 대류는 NTU 상한의 극한으로 0이고 Q = 전도 k S_H/D_h (T_H − T_I)만 남는다.
        heat = pipe_heat_flow(pipe, 0.0, 0.0, 340.0, 305.0, 330.0, pressure, temperature)[1]
        conductivity = tl_conductivity(pipe.fluid, temperature, pressure).value
        @test heat ≈ conductivity * 4 * 1e-4 * 10 / 0.0113^2 * (330 - temperature) rtol = 1e-12
    end

    @testset "4. 망의 해석 야코비안" begin
        for scale in (3e-4, 1e-3)
            @test pipe_jacobian_mismatch_count(build_thermal_liquid_pipe_network("P1"), [2e5], scale) == 0
        end
        @test pipe_jacobian_mismatch_count(build_thermal_liquid_pipe_network("C1"), [3e5, -0.3], 3e-4) == 0
    end

    @testset "5. 변환기의 힘 평형과 체적 변화" begin
        # 정상 상태에서 변환기 압력 = 저장조 압력이고, 스프링 힘 k x = S (p_I − p_atm)이다.
        network = PhysicalNetwork()
        add_component!(network, "inlet", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=4e5,
            reservoir_temperature_K=320), "n0")
        add_component!(network, "restriction", LocalRestrictionTL(; restriction_type=:fixed,
            restriction_area_m2=1e-5, area_m2=1e-4), "n0", "n1")
        add_component!(network, "converter", TranslationalMechanicalConverterTL(; interface_area_m2=1e-3,
            dead_volume_m3=2e-5, initial_pressure_Pa=1e5, initial_temperature_K=320), "n1", "m", "ground", "h")
        add_component!(network, "mass", Mass(; mass_kg=0.5), "m")
        add_component!(network, "spring", TranslationalSpring(; stiffness_N_m=5e4), "m", "ground")
        add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=300), "m", "ground")
        add_component!(network, "sensor", TranslationalMotionSensor(), "m", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=3.0, n_steps=3)
        position_m = result.outputs["net"][2, end]
        @test position_m ≈ 1e-3 * (4e5 - 101325) / 5e4 rtol = 1e-7

        # 막힌 포트의 회전 변환기: ṁ_A = 0, Φ_A = 0, 단열이다. 축 각속도 ω = 0.1π cos(2πt)를 주면 θ = 0.05 sin(2πt),
        # V = V_dead + D θ, dV/dt = D ω다. 상태 식 (ṗ/β − Ṫα)ρV = −ρ dV/dt,
        # ṗ(ρh/β − Tα)V + Ṫ(c_p − hα)ρV = −ρh dV/dt를 RK4로 따로 적분해 비교한다.
        # (공기 항 1/p가 있는 혼합물 밀도는 표 격자 사이에서 선형 보간이라 ρ(T, p) V는 보존량이 아니다.)
        network = PhysicalNetwork()
        add_component!(network, "cap", CapTL(), "a")
        displacement = 1e-8
        dead_volume = 1e-5
        rotational = RotationalMechanicalConverterTL(; volume_displacement_m3_rad=displacement,
            dead_volume_m3=dead_volume, area_m2=1e-4, initial_pressure_Pa=1e6, initial_temperature_K=300)
        add_component!(network, "converter", rotational, "a", "sh", "ground", "h")
        add_component!(network, "drive", ControlledAngularVelocitySource(), "sh", "ground")
        add_component!(network, "sensor", PressureTemperatureSensorTL(; temperature=true), "a")
        system = BlockSystem()
        add_block!(system, "speed", SineWave(; amplitude=0.1 * pi, bias=0.0, frequency_Hz=1.0, phase_rad=pi / 2))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("speed", 1), ("net", 1))
        result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=0.25, n_steps=1)
        fluid = DEFAULT_THERMAL_LIQUID
        function converter_rates(t, state)
            pressure_Pa = state[1]
            temperature_K = state[2]
            volume_m3 = dead_volume + displacement * 0.05 * sin(2pi * t)
            volume_rate = displacement * 0.1pi * cos(2pi * t)
            density = tl_density(fluid, temperature_K, pressure_Pa).value
            energy = tl_internal_energy(fluid, temperature_K, pressure_Pa).value
            bulk_modulus = tl_bulk_modulus(fluid, temperature_K, pressure_Pa).value
            expansion = tl_expansion(fluid, temperature_K, pressure_Pa).value
            specific_heat = tl_specific_heat(fluid, temperature_K, pressure_Pa).value
            enthalpy = energy + pressure_Pa / density
            matrix = [density * volume_m3 / bulk_modulus -density * volume_m3 * expansion;
                (density * enthalpy / bulk_modulus - temperature_K * expansion) * volume_m3 (specific_heat - enthalpy * expansion) * density * volume_m3]
            return matrix \ [-density * volume_rate, -density * enthalpy * volume_rate]
        end
        state = [1e6, 300.0]
        step_s = 0.25 / 2000
        for n in 0:1999
            t = n * step_s
            k1 = converter_rates(t, state)
            k2 = converter_rates(t + step_s / 2, state + step_s / 2 * k1)
            k3 = converter_rates(t + step_s / 2, state + step_s / 2 * k2)
            k4 = converter_rates(t + step_s, state + step_s * k3)
            state += step_s / 6 * (k1 + 2k2 + 2k3 + k4)
        end
        pressure_Pa = result.outputs["net"][1, end]
        temperature_K = result.outputs["net"][2, end]
        @test pressure_Pa ≈ state[1] rtol = 1e-8
        @test temperature_K ≈ state[2] rtol = 1e-10
        # 팽창으로 압력과 온도가 내린다.
        @test pressure_Pa < 1e6
        @test temperature_K < 300
    end

    @testset "6. 독립 기준해" begin
        for name in THERMAL_LIQUID_PIPE_MODELS
            system = build_thermal_liquid_pipe_system(name)
            reference = thermal_liquid_pipe_record(name; simscape=false)
            limits = getproperty(THERMAL_LIQUID_PIPE_REFERENCE_LIMITS, Symbol(name))
            t_end = getproperty(THERMAL_LIQUID_PIPE_END_S, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
                result = simulate(system, method; t_end, n_steps=THERMAL_LIQUID_PIPE_STEPS)
                @test thermal_liquid_pipe_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "7. 사례 파일과 API의 일치" begin
        method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        expected = simulate(build_thermal_liquid_pipe_system("C1"), method; t_end=2.0,
            n_steps=THERMAL_LIQUID_PIPE_STEPS)
        @test run_case(load_case(THERMAL_LIQUID_PIPE_EXAMPLE)) == expected

        text = read(THERMAL_LIQUID_PIPE_EXAMPLE, String)
        mktempdir() do directory
            case_path = joinpath(directory, "pipe.toml")
            write(case_path, replace(text, "interface_area = 1e-3" => "interface_area = 0.0"))
            @test_throws ArgumentError run_case(load_case(case_path))
            write(case_path, replace(text, "rotation_spec = \"input_signal\"" => "rotation_spec = \"velocity\""))
            @test_throws ArgumentError run_case(load_case(case_path))
            pipe_component = """
            [[block.component]]
            name = "pipe"
            type = "pipe_tl"
            nodes = ["n2", "n3", "hp"]
            length = 1.0
            area = 1e-4
            Dh = 0.0113
            dynamic_compressibility = false
            inertia = true

            [[connection]]"""
            write(case_path, replace(text, "[[connection]]" => pipe_component; count=1))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
