# 열액체 기본 망의 매개변수, 물성표 조회, 야코비안, 정상 유량, 보존, 물성 전파와 사례 설정을 검증한다.

using NuriODE: BDF, NDF
import NuriNetwork: if97_region1, water_viscosity, water_conductivity
import NuriNetwork: assemble_network!, NetworkPoint, tl_density, tl_internal_energy, tl_kinematic_viscosity,
    tl_bulk_modulus, tl_expansion, tl_specific_heat

include(joinpath(REPO, "benchmarks", "thermal_liquid_basic_fixtures.jl"))
using .ThermalLiquidBasicFixtures

const THERMAL_LIQUID_TEST_FLUID = ThermalLiquidFluid(; THERMAL_LIQUID_T1_FLUID...)

function simulate_thermal_liquid(system, method_type, t_end; rtol=1e-10, atol=1e-13,
        n_steps=THERMAL_LIQUID_BASIC_STEPS)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

# 입력 없는 망을 풀어 출력 행렬 (행 = 출력, 열 = 시각)과 시각을 반환한다.
function thermal_liquid_outputs(network; t_end=0.01, n_steps=2)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate_thermal_liquid(system, BDF, t_end; n_steps)
    return result.t, result.outputs["net"]
end

# 해석 야코비안과 중심 차분 야코비안을 비교해 어긋난 항목을 반환한다.
function thermal_liquid_jacobian_mismatches(network, inputs)
    block = NetworkBlock(network)
    N = block.unknowns
    z = copy(block.initial_algebraic)
    for k in 1:N
        # 시작값을 조금 흔들어 0인 유량에서만 맞는 경우를 피한다.
        z[k] *= 1 + 0.003 * sin(3k)
        z[k] += 1e-3 * cos(k)
    end
    x = block.initial .* 1.01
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
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

const THERMAL_LIQUID_T1_COMPONENTS = let
    text = read(joinpath(REPO, "examples", "system", "thermal_liquid_basic.toml"), String)
    text[findfirst("[[block.component]]", text)[1]:(findfirst("[[connection]]", text)[1] - 1)]
end

function thermal_liquid_case_text(components)
    return """
    [case]
    name = "thermal_liquid_t1"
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
    amplitude = 1.5e5
    bias = 2e5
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

@testset "열액체 기본 망 (TL)" begin
    @testset "1. 매개변수 검사" begin
        fluid = THERMAL_LIQUID_T1_FLUID
        @test_throws ArgumentError ThermalLiquidFluid(; fluid..., temperatures_K=[250.0, 450.0, 350.0])
        @test_throws ArgumentError ThermalLiquidFluid(; fluid..., temperatures_K=[250.0])
        @test_throws ArgumentError ThermalLiquidFluid(; fluid..., density_kg_m3=fluid.density_kg_m3[1:2, :])
        @test_throws ArgumentError ThermalLiquidFluid(; fluid..., density_kg_m3=-fluid.density_kg_m3)
        @test_throws ArgumentError ThermalLiquidFluid(; fluid..., kinematic_viscosity_m2_s=fill(NaN, 3, 3))
        @test_throws ArgumentError ThermalLiquidFluid(; fluid..., air_fraction=1)
        @test_throws ArgumentError ThermalLiquidFluid(; fluid..., critical_pressure_Pa=5e4)
        @test_throws ArgumentError ThermalLiquidFluid(; fluid..., minimum_temperature_K=500, maximum_temperature_K=400)
        @test_throws ArgumentError ReservoirTL(; pressure_spec=:gauge)
        @test_throws ArgumentError ReservoirTL(; area_m2=0)
        @test_throws ArgumentError FlowResistanceTL(; nominal_mass_flow_kg_s=0)
        @test_throws ArgumentError FlowResistanceTL(; laminar_fraction=-1)
        @test_throws ArgumentError LocalRestrictionTL(; restriction_type=:fixed, restriction_area_m2=0.02, area_m2=0.01)
        @test_throws ArgumentError LocalRestrictionTL(; minimum_area_m2=2e-3, maximum_area_m2=1e-3)
        @test_throws ArgumentError LocalRestrictionTL(; restriction_type=:open)
        @test_throws ArgumentError ConstantVolumeChamberTL(; port_count=5)
        @test_throws ArgumentError ConstantVolumeChamberTL(; volume_m3=0)
        @test_throws ArgumentError PressureSourceTL(; power_spec=:adiabatic)
        @test_throws ArgumentError FlowRateSourceTL(; flow_type=:energy)
        @test_throws ArgumentError FlowRateSensorTL(; mass_flow=false, energy_flow=false)
        @test_throws ArgumentError PressureTemperatureSensorTL(; pressure=false)
        @test_throws ArgumentError ThermodynamicPropertiesSensorTL(; density=false)
        @test_throws ArgumentError TransportPropertiesSensorTL(; dynamic_viscosity=false)

        # 열액체 포트는 사용자 절점 하나에 압력 절점과 에너지 짝 절점 ("이름#T")을 만든다.
        network = PhysicalNetwork()
        @test_throws ArgumentError add_component!(network, "cap", CapTL(), "a#T")
        @test_throws ArgumentError add_component!(network, "resistance", FlowResistanceTL(), "a")
        @test_throws ArgumentError add_component!(network, "chamber", ConstantVolumeChamberTL(; port_count=2), "a", "h")
    end

    @testset "2. 물성표 조회와 혼합물" begin
        fluid = THERMAL_LIQUID_TEST_FLUID
        table = THERMAL_LIQUID_T1_FLUID
        # 공기가 없는 표: 격자점에서 표 값, 칸 가운데에서 네 모서리의 평균이다.
        pure = ThermalLiquidFluid(; table..., air_fraction=0)
        @test tl_density(pure, 350.0, 1.5e6).value == 841.5
        @test tl_density(pure, 300.0, 8e5).value ≈ (905 + 906 + 840 + 841.5) / 4 rtol = 1e-14
        # 온도 방향 선형 연장: u(500 K) = u(450) + (u(450) − u(350)) (500 − 450)/100.
        expected_energy = 310e3 + (310e3 - 105e3) * 0.5
        @test tl_internal_energy(fluid, 500.0, 1e5).value ≈ expected_energy rtol = 1e-14
        @test tl_internal_energy(fluid, 500.0, 1e5).slope_T ≈ (310e3 - 105e3) / 100 rtol = 1e-14
        # 동점성 계수는 가장 가까운 값으로 연장한다: 잘린 방향의 기울기는 0이다.
        viscosity = tl_kinematic_viscosity(pure, 500.0, 1e5)
        @test viscosity.value == 2.5e-6
        @test viscosity.slope_T == 0

        # 대기 격자점 (T_atm, p_atm)에서 혼합물 밀도 = α_a p_atm/(R T_atm) + (1 − α_a) ρ_L다.
        air_fraction = 0.02
        atmospheric = ThermalLiquidFluid(; table..., temperatures_K=[293.15, 393.15],
            pressures_Pa=[101325.0, 1e6], density_kg_m3=[900 901; 850 851],
            bulk_modulus_Pa=fill(1.5e9, 2, 2), expansion_1_K=fill(7e-4, 2, 2),
            internal_energy_J_kg=[0 0; 2e5 2e5], specific_heat_J_kgK=fill(2000.0, 2, 2),
            kinematic_viscosity_m2_s=fill(1e-5, 2, 2), conductivity_W_mK=fill(0.13, 2, 2),
            air_fraction, air_dissolution=false)
        expected_density = air_fraction * 101325 / (287 * 293.15) + (1 - air_fraction) * 900
        @test tl_density(atmospheric, 293.15, 101325.0).value ≈ expected_density rtol = 1e-14
    end

    @testset "3. 해석 야코비안" begin
        network = PhysicalNetwork()
        add_component!(network, "settings", ThermalLiquidSettingsTL(; THERMAL_LIQUID_T1_FLUID...), "a")
        add_component!(network, "inlet", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5,
            reservoir_temperature_K=330), "a")
        add_component!(network, "pressure_source", PressureSourceTL(), "a", "a2")
        add_component!(network, "flow_sensor", FlowRateSensorTL(; volumetric_flow=true), "a2", "a3")
        add_component!(network, "resistance", FlowResistanceTL(; nominal_pressure_drop_Pa=1e5,
            nominal_mass_flow_kg_s=0.1), "a3", "b")
        add_component!(network, "chamber", ConstantVolumeChamberTL(; volume_m3=1e-3, port_count=2), "b", "c", "h")
        add_component!(network, "restriction", LocalRestrictionTL(), "c", "d")
        add_component!(network, "flow_source", FlowRateSourceTL(; flow_type=:volumetric), "d", "e")
        add_component!(network, "outlet", ReservoirTL(; pressure_input=true, temperature_input=true), "e")
        add_component!(network, "temperature", TemperatureSource(; temperature_K=300), "hs")
        add_component!(network, "thermal_resistance", ThermalResistance(; resistance_K_W=0.01), "hs", "h")
        # 입력: 압력 원천 Δp, 조임 면적, 부피 유량 (양과 음), 출구 압력, 출구 온도.
        @test isempty(thermal_liquid_jacobian_mismatches(network, [2e4, 3e-4, 1e-4, 2e5, 310.0]))
        @test isempty(thermal_liquid_jacobian_mismatches(network, [2e4, 3e-4, -1e-4, 2e5, 310.0]))
    end

    @testset "4. 정상 유량의 닫힌 식" begin
        # 유동 저항: p_A − p_B = K ṁ √(ṁ² + ṁ_lam²), K = Δp_nom/ṁ_nom², ṁ_lam = 1e-3 ṁ_nom.
        network = PhysicalNetwork()
        add_component!(network, "settings", ThermalLiquidSettingsTL(; THERMAL_LIQUID_T1_FLUID...), "a")
        add_component!(network, "inlet", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5,
            reservoir_temperature_K=320), "a")
        add_component!(network, "flow_sensor", FlowRateSensorTL(; energy_flow=false), "a", "b")
        add_component!(network, "resistance", FlowResistanceTL(; nominal_pressure_drop_Pa=2e5,
            nominal_mass_flow_kg_s=0.2), "b", "c")
        add_component!(network, "outlet", ReservoirTL(), "c")
        _, outputs = thermal_liquid_outputs(network)
        coefficient = 2e5 / 0.2^2
        laminar_flow = 2e-4
        drop_Pa = 3e5 - 101325
        mass_flow = outputs[1, end]
        @test coefficient * mass_flow * sqrt(mass_flow^2 + laminar_flow^2) ≈ drop_Pa rtol = 1e-10

        # 질량 유량 원천과 부피 유량 센서: V ρ(T, p) = ṁ, ρ는 센서 절점의 설정 물성 밀도다.
        network = PhysicalNetwork()
        add_component!(network, "settings", ThermalLiquidSettingsTL(; THERMAL_LIQUID_T1_FLUID...), "a")
        add_component!(network, "inlet", ReservoirTL(; reservoir_temperature_K=320), "a")
        add_component!(network, "flow_source", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=0.05),
            "a", "b")
        add_component!(network, "flow_sensor", FlowRateSensorTL(; volumetric_flow=true), "b", "c")
        add_component!(network, "resistance", FlowResistanceTL(), "c", "d")
        add_component!(network, "outlet", ReservoirTL(), "d")
        add_component!(network, "state_sensor", PressureTemperatureSensorTL(; temperature=true), "b")
        _, outputs = thermal_liquid_outputs(network)
        @test outputs[1, end] ≈ 0.05 rtol = 1e-12
        sensor_density = tl_density(THERMAL_LIQUID_TEST_FLUID, outputs[5, end], outputs[4, end]).value
        @test outputs[2, end] * sensor_density ≈ 0.05 rtol = 1e-12
    end

    @testset "5. 닫힌 체적실의 상태 방정식" begin
        # 막힌 강체 체적실에 Q = 500 W. Simscape와 같이 질량과 에너지 식은 표의 β, α, c_p를 쓴다:
        # (ṗ/β − Ṫα)ρV = 0, ṗ(ρh/β − Tα)V + Ṫ(c_p − hα)ρV = Q.
        # 표의 ρ, β, α가 서로 맞지 않으면 ρ(T, p)V는 일정하지 않다. 그래서 이 식을 RK4로 따로 적분해 비교한다.
        network = PhysicalNetwork()
        add_component!(network, "settings", ThermalLiquidSettingsTL(; THERMAL_LIQUID_T1_FLUID...), "a")
        add_component!(network, "chamber", ConstantVolumeChamberTL(; volume_m3=5e-4, initial_pressure_Pa=3e5,
            initial_temperature_K=300), "a", "h")
        add_component!(network, "cap", CapTL(), "a")
        add_component!(network, "heater", HeatFlowRateSource(; heat_flow_W=500), "ground", "h")
        add_component!(network, "sensor", PressureTemperatureSensorTL(; temperature=true), "a")
        t, outputs = thermal_liquid_outputs(network; t_end=2.0, n_steps=4)
        fluid = THERMAL_LIQUID_TEST_FLUID
        volume_m3 = 5e-4
        heat_W = 500.0
        function chamber_rates(state)
            pressure_Pa = state[1]
            temperature_K = state[2]
            density = tl_density(fluid, temperature_K, pressure_Pa).value
            energy = tl_internal_energy(fluid, temperature_K, pressure_Pa).value
            bulk_modulus = tl_bulk_modulus(fluid, temperature_K, pressure_Pa).value
            expansion = tl_expansion(fluid, temperature_K, pressure_Pa).value
            specific_heat = tl_specific_heat(fluid, temperature_K, pressure_Pa).value
            enthalpy = energy + pressure_Pa / density
            matrix = [density * volume_m3 / bulk_modulus -density * volume_m3 * expansion;
                (density * enthalpy / bulk_modulus - temperature_K * expansion) * volume_m3 (specific_heat - enthalpy * expansion) * density * volume_m3]
            return matrix \ [0.0, heat_W]
        end
        state = [3e5, 300.0]
        step_s = 2.0 / 4000
        for n in 1:4000
            k1 = chamber_rates(state)
            k2 = chamber_rates(state + step_s / 2 * k1)
            k3 = chamber_rates(state + step_s / 2 * k2)
            k4 = chamber_rates(state + step_s * k3)
            state += step_s / 6 * (k1 + 2k2 + 2k3 + k4)
        end
        @test outputs[1, end] ≈ state[1] rtol = 1e-8
        @test outputs[2, end] ≈ state[2] rtol = 1e-10
        # 가열로 압력이 오른다 (닫힌 강체 부피).
        @test outputs[1, end] > 3e5
    end

    @testset "6. 물성 전파와 충돌" begin
        network = PhysicalNetwork()
        add_component!(network, "settings", ThermalLiquidSettingsTL(; THERMAL_LIQUID_T1_FLUID...), "a")
        add_component!(network, "inlet", ReservoirTL(), "a")
        add_component!(network, "resistance", FlowResistanceTL(), "a", "b")
        add_component!(network, "properties", ThermodynamicPropertiesSensorTL(), "b")
        _, outputs = thermal_liquid_outputs(network)
        # 저항 건너편 센서도 설정 블록의 밀도를 쓴다.
        @test outputs[1, end] ≈ tl_density(THERMAL_LIQUID_TEST_FLUID, 293.15, 101325.0).value rtol = 1e-10

        add_component!(network, "second_settings", ThermalLiquidSettingsTL(; THERMAL_LIQUID_T1_FLUID...), "b")
        @test_throws ArgumentError NetworkBlock(network)
    end

    @testset "7. 독립 기준해" begin
        for name in THERMAL_LIQUID_BASIC_MODELS
            system = build_thermal_liquid_basic_system(name)
            reference = thermal_liquid_basic_record(name; simscape=false)
            limits = getproperty(THERMAL_LIQUID_BASIC_REFERENCE_LIMITS, Symbol(name))
            t_end = getproperty(THERMAL_LIQUID_BASIC_END_S, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_thermal_liquid(system, method_type, t_end)
                @test thermal_liquid_basic_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "8. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "thermal_liquid_basic.toml")
        expected = simulate_thermal_liquid(build_thermal_liquid_basic_system("T1"), BDF, 2.0; rtol=1e-8, atol=1e-11)
        @test run_case(load_case(example_path)) == expected

        mktempdir() do directory
            case_path = joinpath(directory, "liquid.toml")
            write(case_path, thermal_liquid_case_text(THERMAL_LIQUID_T1_COMPONENTS))
            @test run_case(load_case(case_path)) == expected

            invalid_volume = replace(THERMAL_LIQUID_T1_COMPONENTS, "volume = 5e-4" => "volume = 0.0")
            write(case_path, thermal_liquid_case_text(invalid_volume))
            @test_throws ArgumentError run_case(load_case(case_path))

            ragged_table = replace(THERMAL_LIQUID_T1_COMPONENTS, "[775.0, 777.0, 810.0]" => "[775.0, 777.0]")
            write(case_path, thermal_liquid_case_text(ragged_table))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_type = replace(THERMAL_LIQUID_T1_COMPONENTS, "restriction_type = \"fixed\"" => "restriction_type = \"open\"")
            write(case_path, thermal_liquid_case_text(invalid_type))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end

    @testset "9. 기본 물 물성 (IAPWS 검증점)" begin
        # IAPWS-IF97 (2007) 표 5: (T [K], p [Pa], v [m³/kg], u [J/kg], c_p [J/(kg K)]).
        if97_points = (
            (300.0, 3e6, 0.100215168e-2, 0.112324818e6, 0.417301218e4),
            (300.0, 80e6, 0.971180894e-3, 0.106448356e6, 0.401008987e4),
            (500.0, 3e6, 0.120241800e-2, 0.971934985e6, 0.465580682e4),
        )
        for (temperature_K, pressure_Pa, volume_m3_kg, energy_J_kg, heat_J_kgK) in if97_points
            state = if97_region1(temperature_K, pressure_Pa)
            @test 1 / state.density_kg_m3 ≈ volume_m3_kg rtol = 1e-8
            @test state.internal_energy_J_kg ≈ energy_J_kg rtol = 1e-8
            @test state.specific_heat_J_kgK ≈ heat_J_kgK rtol = 1e-8
        end
        # IAPWS R12-08 (점도) 표 4: (T [K], ρ [kg/m³], μ [μPa s]), 임계 증강 없음 (μ₂ = 1).
        viscosity_points = ((298.15, 998.0, 889.735100), (373.15, 1000.0, 307.883622), (433.15, 1000.0, 217.685358))
        for (temperature_K, density_kg_m3, viscosity_uPa_s) in viscosity_points
            @test water_viscosity(temperature_K, density_kg_m3) ≈ viscosity_uPa_s * 1e-6 rtol = 1e-8
        end
        # IAPWS R15-11 (열전도도) 표 7: 620 K, 20 MPa와 50 MPa (산업용 식, 임계 증강 포함).
        @test water_conductivity(620.0, 20e6) ≈ 0.481485195 rtol = 1e-8
        @test water_conductivity(620.0, 50e6) ≈ 0.545038940 rtol = 1e-8

        # MATLAB 시험 모델이 읽는 CSV가 이 식의 값과 비트까지 같아야 한다 (%.17e는 Float64를 그대로 되살린다).
        csv_path = joinpath(REPO, "benchmarks", "data", "thermal_liquid_water_iapws.csv")
        mismatches = 0
        for line in readlines(csv_path)[2:end]
            values = parse.(Float64, split(line, ','))
            state = if97_region1(values[1], values[2])
            density_kg_m3 = state.density_kg_m3
            expected = (density_kg_m3, 1 / state.compressibility_1_Pa, state.expansion_1_K,
                state.internal_energy_J_kg, state.specific_heat_J_kgK,
                water_viscosity(values[1], density_kg_m3) / density_kg_m3, water_conductivity(values[1], values[2]))
            for k in 1:7
                if values[k + 2] != expected[k]
                    mismatches += 1
                end
            end
        end
        @test mismatches == 0
    end
end
