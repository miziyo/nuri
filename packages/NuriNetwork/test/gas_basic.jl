# 기체 기본 망의 매개변수, 완전 기체 물성, 부품 야코비안, 정상 유량, 닫힌 체적실 보존, 독립 기준해와 사례 설정을 검증한다.

using NuriODE: BDF, NDF
import NuriNetwork: LocalView, NetworkPoint, evaluate!, gas_density, gas_enthalpy, gas_sound_speed, gas_entropy,
    with_domain_parameters

include(joinpath(REPO, "benchmarks", "gas_basic_fixtures.jl"))
using .GasBasicFixtures

const HELIUM_LIKE = GasProperties(; GAS_G2_PROPERTIES...)

function simulate_gas(system, method_type, t_end; rtol=1e-10, atol=1e-13, n_steps=GAS_BASIC_STEPS)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

# 입력 없는 망을 풀어 출력 행렬 (행 = 출력, 열 = 시각)과 시각을 반환한다.
function gas_outputs(network; t_end=0.01, n_steps=2)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate_gas(system, BDF, t_end; n_steps)
    return result.t, result.outputs["net"]
end

# 부품 하나의 해석 야코비안과 중심 차분 야코비안을 비교해 어긋난 항목을 반환한다.
# 국소 미지수 z = (포트 위치량, 내부 미지수)이고 포트 절점 행은 그 부품이 더하는 유량이다.
function gas_component_mismatches(component, port_values, internal_values; inputs=Float64[], states=Float64[])
    port_count = length(port_values)
    internal_count = length(internal_values)
    N = port_count + internal_count
    view = LocalView(collect(1:port_count), (port_count + 1):N, 1:length(states), 1:length(inputs), 1:0, 1:0)
    z = Float64[port_values; internal_values]
    residual = zeros(N)
    jacobian = zeros(N, N)
    evaluate!(residual, jacobian, component, view, NetworkPoint(z, states, inputs, 0.0), nothing)
    difference_jacobian = zeros(N, N)
    scratch = zeros(N, N)
    for k in 1:N
        h = 1e-7 * max(1.0, abs(z[k]))
        z_plus = copy(z)
        z_plus[k] += h
        z_minus = copy(z)
        z_minus[k] -= h
        residual_plus = zeros(N)
        residual_minus = zeros(N)
        evaluate!(residual_plus, scratch, component, view, NetworkPoint(z_plus, states, inputs, 0.0), nothing)
        evaluate!(residual_minus, scratch, component, view, NetworkPoint(z_minus, states, inputs, 0.0), nothing)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale)
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

const GAS_G2_COMPONENTS = let
    text = read(joinpath(REPO, "examples", "system", "gas_basic.toml"), String)
    text[findfirst("[[block.component]]", text)[1]:(findfirst("[[connection]]", text)[1] - 1)]
end

function gas_case_text(components)
    return """
    [case]
    name = "gas_g2"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-10
    absolute_tolerance = 1e-13
    t_end = 2.0
    n_steps = 200

    [[block]]
    name = "u1"
    type = "sine_wave"
    amplitude = 1.5e5
    bias = 0.2e5
    frequency_SI = 1.0
    phase = 0.0

    [[block]]
    name = "u2"
    type = "sine_wave"
    amplitude = 0.5e-3
    bias = 1e-3
    frequency_SI = 0.5
    phase = 1.0

    [[block]]
    name = "net"
    type = "physical_network"

    $components
    [[connection]]
    from = "u1:1"
    to = "net:1"

    [[connection]]
    from = "u2:1"
    to = "net:2"
    """
end

@testset "기체 기본 망 (G)" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError GasProperties(; specific_heat_J_kgK=280)
        @test_throws ArgumentError GasProperties(; compressibility_factor=0)
        @test_throws ArgumentError GasProperties(; minimum_temperature_K=400, maximum_temperature_K=300)
        @test_throws ArgumentError GasProperties(; atmospheric_pressure_Pa=0.5)
        @test_throws ArgumentError GasProperties(; reversal_mach=0)
        @test_throws ArgumentError ReservoirG(; pressure_spec=:gauge)
        @test_throws ArgumentError ReservoirG(; area_m2=0)
        @test_throws ArgumentError FlowResistanceG(; nominal_mass_flow_kg_s=0)
        @test_throws ArgumentError FlowResistanceG(; nominal_density_kg_m3=-1)
        @test_throws ArgumentError LocalRestrictionG(; restriction_type=:fixed, restriction_area_m2=0.02, area_m2=0.01)
        @test_throws ArgumentError LocalRestrictionG(; minimum_area_m2=2e-3, maximum_area_m2=1e-3)
        @test_throws ArgumentError LocalRestrictionG(; laminar_pressure_ratio=1)
        @test_throws ArgumentError LocalRestrictionG(; restriction_type=:open)
        @test_throws ArgumentError ConstantVolumeChamberG(; port_count=5)
        @test_throws ArgumentError ConstantVolumeChamberG(; volume_m3=0)
        @test_throws ArgumentError PressureSourceG(; power_spec=:adiabatic)
        @test_throws ArgumentError FlowRateSourceG(; volumetric_flow_conditions=:normal)
        @test_throws ArgumentError FlowRateSensorG(; mass_flow=false, energy_flow=false)
        @test_throws ArgumentError MachNumberSensorG(; area_m2=0)
        @test_throws ArgumentError PressureTemperatureSensorG(; pressure=false)
        @test_throws ArgumentError ThermodynamicPropertiesSensorG(; density=false)
        @test_throws ArgumentError TransportPropertiesSensorG(; dynamic_viscosity=false)

        # 기체 포트는 사용자 절점 하나에 압력 절점과 에너지 짝 절점 ("이름#T")을 만든다.
        network = PhysicalNetwork()
        @test_throws ArgumentError add_component!(network, "cap", CapG(), "a#T")
        @test_throws ArgumentError add_component!(network, "resistance", FlowResistanceG(), "a")

        # 같은 연결 묶음에 물성 블록이 둘이면 오류다.
        network = PhysicalNetwork()
        add_component!(network, "properties", GasPropertiesG(; GAS_G2_PROPERTIES...), "a")
        add_component!(network, "inlet", ReservoirG(), "a")
        add_component!(network, "resistance", FlowResistanceG(), "a", "b")
        add_component!(network, "second_properties", GasPropertiesG(), "b")
        @test_throws ArgumentError NetworkBlock(network)
    end

    @testset "2. 완전 기체 물성" begin
        gas = HELIUM_LIKE
        ZR = 1.02 * 2077.0
        # ρ = p/(Z R T), h = h_ref + c_p (T − T_ref), a = √(c_p/c_v Z R T), c_v = c_p − Z R.
        @test gas_density(gas, 310.0, 2e5) ≈ 2e5 / (ZR * 310) rtol = 1e-14
        @test gas_enthalpy(gas, 350.0) ≈ 1.5e6 + 5193 * 50 rtol = 1e-14
        @test gas_sound_speed(gas, 310.0) ≈ sqrt(5193 / (5193 - ZR) * ZR * 310) rtol = 1e-14
        # 음속은 T_min (1 K) 아래에서 T_min으로 자른다.
        @test gas_sound_speed(gas, 0.5) == gas_sound_speed(gas, 1.0)
        # 로그 보호 ln*(x) = x − 1 (x < 1): ρ = exp(ln* p − ln(Z R) − ln* T).
        @test gas_density(gas, 0.5, 2e5) ≈ exp(log(2e5) - log(ZR) + 0.5) rtol = 1e-14
        @test gas_density(gas, 300.0, 0.5) ≈ exp(-0.5 - log(ZR) - log(300.0)) rtol = 1e-14
        # s = c_p ln T − Z R ln p.
        @test gas_entropy(gas, 320.0, 3e5) ≈ 5193 * log(320.0) - ZR * log(3e5) rtol = 1e-14
        # 기본 공기는 Simscape 기본 사양과 같다.
        air = NuriNetwork.DEFAULT_GAS
        @test gas_density(air, 293.15, 101325.0) ≈ 101325 / (287 * 293.15) rtol = 1e-14
        @test gas_sound_speed(air, 293.15) ≈ sqrt(1000 / 713 * 287 * 293.15) rtol = 1e-14
    end

    @testset "3. 부품 야코비안" begin
        air = NuriNetwork.DEFAULT_GAS
        helium = HELIUM_LIKE
        h(T) = gas_enthalpy(air, T)
        with_gas(component, gas) = with_domain_parameters(component, (gas, gas, gas, gas))

        # 국부 조임: 막힌 흐름과 막히지 않은 흐름, 두 방향. z = (p_A, T_A, p_B, T_B, ṁ, Φ_A, Φ_B, ht_I,
        # T_outA, T_outB, p_R, T_R, T_A', T_B', v_R).
        restriction = LocalRestrictionG(; maximum_area_m2=2e-5, area_m2=1e-3)
        choked = [0.004, 1700.0, -1700.0, h(300), 299.0, 295.0, 1.6e5, 250.0, 299.5, 299.0, 310.0]
        unchoked = [0.003, 1300.0, -1300.0, h(300), 299.0, 297.0, 2.75e5, 290.0, 299.5, 299.2, 150.0]
        @test isempty(gas_component_mismatches(restriction, [3e5, 300.0, 1e5, 290.0], choked; inputs=[1.5e-5]))
        @test isempty(gas_component_mismatches(restriction, [3e5, 300.0, 2.8e5, 290.0], unchoked; inputs=[1.5e-5]))
        reverse_choked = choked .* [-1, -1, -1, 1, 1, 1, 1, 1, 1, 1, -1]
        reverse_unchoked = unchoked .* [-1, -1, -1, 1, 1, 1, 1, 1, 1, 1, -1]
        @test isempty(gas_component_mismatches(restriction, [1e5, 290.0, 3e5, 300.0], reverse_choked;
            inputs=[1.5e-5]))
        @test isempty(gas_component_mismatches(restriction, [2.8e5, 290.0, 3e5, 300.0], reverse_unchoked;
            inputs=[1.5e-5]))

        # 유동 저항 (공칭 밀도 사용), 두 방향.
        resistance = FlowResistanceG(; nominal_pressure_drop_Pa=1e5, nominal_mass_flow_kg_s=0.01,
            nominal_density_kg_m3=1.2, area_m2=1e-3)
        for mass_flow in (0.008, -0.008)
            internals = [mass_flow, 2000.0, -2000.0, h(305), 304.0, 306.0]
            @test isempty(gas_component_mismatches(resistance, [2e5, 300.0, 1.2e5, 310.0], internals))
        end

        # 저장조 (압력, 온도 입력), 두 방향.
        reservoir = with_gas(ReservoirG(; pressure_input=true, temperature_input=true, area_m2=1e-3), helium)
        for mass_flow in (2e-3, -2e-3)
            @test isempty(gas_component_mismatches(reservoir, [2e5, 305.0], [mass_flow, 3000.0, 308.0];
                inputs=[2e5, 310.0]))
        end

        # 등엔트로피 압력 원천과 실제 조건 부피 유량 원천, 두 방향 (ṁ = 0의 꺾임은 피한다).
        pressure_source = with_gas(PressureSourceG(; area_A_m2=1e-3, area_B_m2=1e-3), helium)
        flow_source = with_gas(FlowRateSourceG(; flow_type=:volumetric, volumetric_flow_conditions=:actual,
            area_A_m2=1e-3, area_B_m2=8e-4), helium)
        hh(T) = gas_enthalpy(helium, T)
        for sign in (1, -1)
            internals = [sign * 2e-3, sign * 3000.0, -sign * 3100.0, hh(320), 318.0, 322.0, 316.0, 325.0]
            ports = [2e5, 310.0, 2.2e5, 330.0]
            @test isempty(gas_component_mismatches(pressure_source, ports, internals; inputs=[2e4]))
            @test isempty(gas_component_mismatches(flow_source, ports, internals; inputs=[sign * 1e-3]))
        end

        # 2포트 체적실과 열 포트. z = (p_A, T_A, p_B, T_B, T_H, 포트마다 ṁ, Φ, T_out, Q), 상태 (p_I, T_I).
        chamber = with_gas(ConstantVolumeChamberG(; volume_m3=2e-3, port_count=2, area_A_m2=1e-3,
            area_B_m2=8e-4), helium)
        internals = [2e-3, 3000.0, 300.0, -1e-3, -1500.0, 301.0, 10.0]
        @test isempty(gas_component_mismatches(chamber, [2e5, 305.0, 2e5, 300.0, 320.0], internals;
            states=[2e5, 300.0]))

        # 유량 센서와 Mach 센서 (선형 통과 식).
        @test isempty(gas_component_mismatches(FlowRateSensorG(), [2e5, 300.0, 2e5, 300.0], [0.01, 4000.0]))
        @test isempty(gas_component_mismatches(MachNumberSensorG(), [2e5, 300.0, 2e5, 300.0], [0.01, 4000.0]))
    end

    @testset "4. 정상 유량의 닫힌 식" begin
        air = NuriNetwork.DEFAULT_GAS
        # 유동 저항: p_A − p_B = K ṁ √(ṁ² + ṁ_lam²), K = Δp_nom/ṁ_nom², ṁ_lam = 1e-3 ṁ_nom.
        network = PhysicalNetwork()
        add_component!(network, "inlet", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=2e5,
            reservoir_temperature_K=320), "a")
        add_component!(network, "flow_sensor", FlowRateSensorG(; energy_flow=false), "a", "b")
        add_component!(network, "resistance", FlowResistanceG(; nominal_pressure_drop_Pa=1e5,
            nominal_mass_flow_kg_s=0.01, area_m2=1e-3), "b", "c")
        add_component!(network, "outlet", ReservoirG(; area_m2=1e-3), "c")
        _, outputs = gas_outputs(network)
        coefficient = 1e5 / 0.01^2
        mass_flow = outputs[1, end]
        @test coefficient * mass_flow * sqrt(mass_flow^2 + 1e-10) ≈ 2e5 - 101325 rtol = 1e-10

        # 막힌 국부 조임의 r → 0 한계 (r = 1e-6, 포트 운동 에너지 무시):
        # T_R = 2T₀/(γ + 1), p_R = p₀/(1 + γ/2), ṁ = C_d ρ_R a_R S_R.
        # Simscape 식은 등엔트로피 노즐이 아니라 조임 안의 비압축 동압 회복 p₀ − p_R = ½ ρ_R a_R²을 쓴다.
        # 유량이 역류 문턱 ṁ_rev = Mach_rev ρ a S보다 작으므로 포트 대류가 양쪽 저장조 온도를 섞는다.
        # 그래서 출구 저장조도 300 K로 둔다.
        network = PhysicalNetwork()
        add_component!(network, "inlet", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=5e5,
            reservoir_temperature_K=300), "a")
        add_component!(network, "flow_sensor", FlowRateSensorG(; energy_flow=false), "a", "b")
        add_component!(network, "restriction", LocalRestrictionG(; restriction_type=:fixed,
            restriction_area_m2=1e-8, area_m2=1e-2), "b", "c")
        add_component!(network, "outlet", ReservoirG(; reservoir_temperature_K=300), "c")
        _, outputs = gas_outputs(network)
        gamma = 1000 / 713
        restriction_temperature = 2 * 300 / (gamma + 1)
        restriction_pressure = 5e5 / (1 + gamma / 2)
        restriction_density = gas_density(air, restriction_temperature, restriction_pressure)
        expected_flow = 0.64 * restriction_density * gas_sound_speed(air, restriction_temperature) * 1e-8
        @test outputs[1, end] ≈ expected_flow rtol = 1e-5

        # 막히지 않은 조임 (r = 1e-6, Δp = 2e4 Pa)을 같은 식의 독립 1차원 풀이와 비교한다.
        # 미지수 v: T_R = T₀ − v²/(2c_p), p_R = p₀ − ½ ρ_R v², ½ ρ_R v √(v² + c²) = Δp,
        # c² = 2 Δp_lam/ρ_R, Δp_lam = p̄ (1 − B_lam). 고정점 반복으로 p_R을, 이분법으로 v를 푼다.
        inlet_pressure = 101325 + 2e4
        network = PhysicalNetwork()
        add_component!(network, "inlet", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=inlet_pressure,
            reservoir_temperature_K=300), "a")
        add_component!(network, "flow_sensor", FlowRateSensorG(; energy_flow=false), "a", "b")
        add_component!(network, "restriction", LocalRestrictionG(; restriction_type=:fixed,
            restriction_area_m2=1e-8, area_m2=1e-2), "b", "c")
        add_component!(network, "outlet", ReservoirG(; reservoir_temperature_K=300), "c")
        _, outputs = gas_outputs(network)
        laminar_drop = (inlet_pressure + 101325) / 2 * (1 - 0.999)
        function momentum_residual(velocity)
            temperature = 300 - velocity^2 / 2000
            pressure = inlet_pressure
            for iteration in 1:100
                pressure = inlet_pressure - gas_density(air, temperature, pressure) * velocity^2 / 2
            end
            density = gas_density(air, temperature, pressure)
            laminar_term = 2 * laminar_drop / density
            return density * velocity * sqrt(velocity^2 + laminar_term) / 2 - 2e4, density
        end
        low = 0.0
        high = 300.0
        for iteration in 1:200
            middle = (low + high) / 2
            if momentum_residual(middle)[1] > 0
                high = middle
            else
                low = middle
            end
        end
        velocity = (low + high) / 2
        density = momentum_residual(velocity)[2]
        @test outputs[1, end] ≈ 0.64 * density * velocity * 1e-8 rtol = 1e-5

        # 질량 유량 원천과 부피 유량 센서: V ρ(T, p) = ṁ (실제 조건), 표준 조건은 ρ(T_std, p_std).
        network = PhysicalNetwork()
        add_component!(network, "inlet", ReservoirG(; reservoir_temperature_K=320), "a")
        add_component!(network, "flow_source", FlowRateSourceG(; source_type=:constant, mass_flow_kg_s=0.01),
            "a", "b")
        add_component!(network, "flow_sensor", FlowRateSensorG(; volumetric_flow=true), "b", "c")
        add_component!(network, "standard_sensor", FlowRateSensorG(; mass_flow=false, volumetric_flow=true,
            energy_flow=false, volumetric_flow_conditions=:standard), "c", "d")
        add_component!(network, "resistance", FlowResistanceG(), "d", "e")
        add_component!(network, "outlet", ReservoirG(), "e")
        add_component!(network, "state_sensor", PressureTemperatureSensorG(; temperature=true), "b")
        # 절대 기준 (절점 "ground", p = 0, T = 0)과의 차이는 절대값과 같다.
        add_component!(network, "ground_sensor", PressureTemperatureSensorG(; reference=:difference, temperature=true),
            "b", "ground")
        _, outputs = gas_outputs(network)
        @test outputs[7, end] == outputs[5, end]
        @test outputs[8, end] == outputs[6, end]
        @test outputs[1, end] ≈ 0.01 rtol = 1e-12
        @test outputs[2, end] * gas_density(air, outputs[6, end], outputs[5, end]) ≈ 0.01 rtol = 1e-12
        @test outputs[4, end] * gas_density(air, 293.15, 101325.0) ≈ 0.01 rtol = 1e-12
    end

    @testset "5. 닫힌 체적실의 질량과 에너지 보존" begin
        # 막힌 강체 체적실에 Q = 500 W: m = p V/(Z R T)는 일정하고 U = m c_v T는 Q t만큼 는다.
        # 그래서 T(t) = T₀ + Q t/(m c_v), p(t) = p₀ T(t)/T₀다.
        network = PhysicalNetwork()
        add_component!(network, "properties", GasPropertiesG(; GAS_G2_PROPERTIES...), "a")
        add_component!(network, "chamber", ConstantVolumeChamberG(; volume_m3=2e-3, initial_pressure_Pa=3e5,
            initial_temperature_K=300), "a", "h")
        add_component!(network, "cap", CapG(), "a")
        add_component!(network, "heater", HeatFlowRateSource(; heat_flow_W=500), "ground", "h")
        add_component!(network, "sensor", PressureTemperatureSensorG(; temperature=true), "a")
        add_component!(network, "properties_sensor", ThermodynamicPropertiesSensorG(), "a")
        t, outputs = gas_outputs(network; t_end=2.0, n_steps=4)
        ZR = 1.02 * 2077.0
        mass_kg = 3e5 * 2e-3 / (ZR * 300)
        expected_temperature = 300 + 500 * t[end] / (mass_kg * (5193 - ZR))
        @test outputs[2, end] ≈ expected_temperature rtol = 1e-10
        @test outputs[1, end] ≈ 3e5 * expected_temperature / 300 rtol = 1e-10
        # 절점 밀도 × 부피 = 처음 질량.
        @test outputs[3, end] * 2e-3 ≈ mass_kg rtol = 1e-10
    end

    @testset "6. 독립 기준해" begin
        for name in GAS_BASIC_MODELS
            system = build_gas_basic_system(name)
            reference = gas_basic_record(name; simscape=false)
            limits = getproperty(GAS_BASIC_REFERENCE_LIMITS, Symbol(name))
            t_end = getproperty(GAS_BASIC_END_S, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_gas(system, method_type, t_end)
                @test gas_basic_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "7. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "gas_basic.toml")
        expected = simulate_gas(build_gas_basic_system("G2"), BDF, 2.0; rtol=1e-10, atol=1e-13)
        @test run_case(load_case(example_path)) == expected

        mktempdir() do directory
            case_path = joinpath(directory, "gas.toml")
            write(case_path, gas_case_text(GAS_G2_COMPONENTS))
            @test run_case(load_case(case_path)) == expected

            invalid_volume = replace(GAS_G2_COMPONENTS, "volume = 2e-3" => "volume = 0.0")
            write(case_path, gas_case_text(invalid_volume))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_gas = replace(GAS_G2_COMPONENTS, "cp_ref = 5193.0" => "cp_ref = 1000.0")
            write(case_path, gas_case_text(invalid_gas))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_type = replace(GAS_G2_COMPONENTS, "power_spec = \"none\"" => "power_spec = \"adiabatic\"")
            write(case_path, gas_case_text(invalid_type))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
