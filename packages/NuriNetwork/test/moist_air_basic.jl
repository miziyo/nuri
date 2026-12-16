# 습공기 기본 망의 물성식, 매개변수, 습도 지정, 부품 야코비안, 닫힌 체적실 보존과 응결, 독립 기준해와 사례 설정을 검증한다.
# 부품 야코비안 도우미 gas_component_mismatches는 gas_basic.jl의 것을 쓴다.

using NuriODE: BDF, NDF
import NuriNetwork: water_saturation_pressure, ice_sublimation_pressure, water_phase_change_enthalpy,
    water_vaporization_curve, moist_air_specific_humidity, saturation_pressure_ratio, moist_air_gas_constant,
    moist_air_specific_heat, dry_air_enthalpy, water_vapor_enthalpy, moist_air_linear_lookup, with_domain_parameters,
    chamber_saturation_humidity

include(joinpath(REPO, "benchmarks", "moist_air_basic_fixtures.jl"))
using .MoistAirBasicFixtures

function simulate_moist_air(system, method_type, t_end; rtol=1e-10, atol=1e-13, n_steps=MOIST_AIR_BASIC_STEPS)
    method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
    return simulate(system, method; t_end, n_steps)
end

# 입력 없는 망을 풀어 시각과 출력 행렬 (행 = 출력, 열 = 시각)을 반환한다.
function moist_air_outputs(network; t_end=0.01, n_steps=2, rtol=1e-10, atol=1e-13)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    result = simulate_moist_air(system, BDF, t_end; n_steps, rtol, atol)
    return result.t, result.outputs["net"]
end

const MOIST_AIR_MA2_COMPONENTS = let
    text = read(joinpath(REPO, "examples", "system", "moist_air_basic.toml"), String)
    text[findfirst("[[block.component]]", text)[1]:(findfirst("[[connection]]", text)[1] - 1)]
end

function moist_air_case_text(components)
    return """
    [case]
    name = "moist_air_ma2"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-10
    absolute_tolerance = 1e-13
    t_end = 4.0
    n_steps = 200

    [[block]]
    name = "u1"
    type = "sine_wave"
    amplitude = 20.0
    bias = 295.0
    frequency_SI = 0.25
    phase = 3.141592653589793

    [[block]]
    name = "net"
    type = "physical_network"

    $components
    [[connection]]
    from = "u1:1"
    to = "net:1"
    """
end

@testset "습공기 기본 망 (MA)" begin
    air = DEFAULT_MOIST_AIR
    R_a = 287.047
    R_w = 461.523

    @testset "1. 물성식 검증점과 파생 표" begin
        # IAPWS SR1-86 (삼중점, 1 atm 끓는점)과 R14-08 (230 K 승화압).
        @test water_saturation_pressure(273.16) ≈ 611.657 rtol = 1e-6
        @test water_saturation_pressure(373.1243) ≈ 101325 rtol = 1e-6
        @test ice_sublimation_pressure(230.0).pressure_Pa ≈ 8.94735 rtol = 1e-6
        # 증발 잠열 h″ − h′ (SR1-86 표의 값).
        @test water_phase_change_enthalpy(273.16) ≈ 2500.5e3 rtol = 1e-4
        @test water_phase_change_enthalpy(373.1243) ≈ 2256.65e3 rtol = 1e-4
        # 이상기체 정압 비열의 교과서 값 (300 K).
        @test moist_air_specific_heat(air, 300.0, 0.0) ≈ 1005 rtol = 2e-3
        @test moist_air_specific_heat(air, 300.0, 1.0) ≈ 1865 rtol = 2e-3

        # 0 °C 계단: −1 °C 칸 (272.15–273.15 K) 안에서 h_w_vap가 융해 잠열 (약 333.6 kJ/kg)만큼 줄어든다.
        grid = air.temperatures_K
        @test 272.15 in grid
        @test 273.15 in grid
        cold = air.phase_change_enthalpy_J_kg[findfirst(==(272.15), grid)]
        warm = air.phase_change_enthalpy_J_kg[findfirst(==(273.15), grid)]
        @test 325e3 < cold - warm < 345e3

        # 파생 표: h는 0 °C에서 0, c_p는 불균등 3점 차분 (손 계산), ln p_ws.
        @test dry_air_enthalpy(air, 273.15) == 0
        @test water_vapor_enthalpy(air, 273.15) == 0
        raw = moist_air_raw_tables()
        i = findfirst(==(272.15), grid)
        delta_minus = grid[i] - grid[i - 1]
        delta_plus = grid[i + 1] - grid[i]
        h = raw.air_enthalpy_J_kg
        expected = -delta_plus / (delta_minus * (delta_minus + delta_plus)) * h[i - 1] +
            (delta_plus - delta_minus) / (delta_minus * delta_plus) * h[i] +
            delta_minus / (delta_plus * (delta_minus + delta_plus)) * h[i + 1]
        @test air.air_specific_heat_J_kgK[i] ≈ expected rtol = 1e-13
        @test air.air_specific_heat_J_kgK[1] ≈ (h[2] - h[1]) / (grid[2] - grid[1]) rtol = 1e-13
        @test air.log_saturation_pressure[i] ≈ log(raw.saturation_pressure_Pa[i]) rtol = 1e-15
        # 기준 스칼라.
        @test air.atmospheric_air_density_kg_m3 ≈ 101325 / (R_a * 293.15) rtol = 1e-14
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError MoistAirProperties(; temperatures_K=[300.0])
        @test_throws ArgumentError MoistAirProperties(; vapor_diffusivity_m2_s=0)
        @test_throws ArgumentError MoistAirProperties(; minimum_temperature_K=100.0)
        @test_throws ArgumentError MoistAirProperties(; atmospheric_pressure_Pa=500)
        @test_throws ArgumentError ReservoirMA(; humidity_spec=:dew_point)
        @test_throws ArgumentError ReservoirMA(; humidity_value=-0.1)
        @test_throws ArgumentError ReservoirMA(; humidity_spec=:wet_bulb_temperature, humidity_value=0)
        @test_throws ArgumentError ReservoirMA(; area_m2=0)
        @test_throws ArgumentError FlowResistanceMA(; nominal_density_kg_m3=-1)
        @test_throws ArgumentError LocalRestrictionMA(; restriction_type=:fixed, restriction_area_m2=0.02, area_m2=0.01)
        @test_throws ArgumentError ConstantVolumeChamberMA(; port_count=5)
        @test_throws ArgumentError ConstantVolumeChamberMA(; condensation_time_constant_s=0)
        @test_throws ArgumentError PressureTemperatureSensorMA(; pressure=false)
        @test_throws ArgumentError FlowRateSensorMA(; mass_flow=false)
        @test_throws ArgumentError with_domain_parameters(FlowRateSensorMA(; standard_relative_humidity=100.0), (air,))

        # 습공기 포트는 사용자 절점 하나에 절점 셋 (이름, 이름#T, 이름#W)을 만든다.
        network = PhysicalNetwork()
        @test_throws ArgumentError add_component!(network, "cap", CapMA(), "a#W")
        # 같은 연결 묶음에 물성 블록이 둘이면 오류다.
        network = PhysicalNetwork()
        add_component!(network, "properties", MoistAirPropertiesMA(), "a")
        add_component!(network, "inlet", ReservoirMA(), "a")
        add_component!(network, "resistance", FlowResistanceMA(), "a", "b")
        add_component!(network, "second_properties", MoistAirPropertiesMA(; vapor_diffusivity_m2_s=30e-6), "b")
        add_component!(network, "outlet", ReservoirMA(), "b")
        @test_throws ArgumentError NetworkBlock(network)
    end

    @testset "3. 습도 지정 다섯 가지의 왕복" begin
        p = 1.2e5
        T = 305.0
        x = 0.012
        ratio = saturation_pressure_ratio(air, p, T)
        R = moist_air_gas_constant(air, x)
        y = x * R_w / R
        # 같은 상태를 다섯 방식으로 지정하면 같은 x_w가 나온다.
        @test moist_air_specific_humidity(air, p, T, :specific_humidity, x) ≈ x rtol = 1e-14
        @test moist_air_specific_humidity(air, p, T, :mole_fraction, y) ≈ x rtol = 1e-13
        @test moist_air_specific_humidity(air, p, T, :relative_humidity, y * ratio) ≈ x rtol = 1e-13
        @test moist_air_specific_humidity(air, p, T, :humidity_ratio, x / (1 - x)) ≈ x rtol = 1e-13
        # 습구 온도: x_w(T_w)를 T_w에 대해 이분법으로 풀어 왕복한다 (x_w는 T_w의 증가 함수).
        low = 250.0
        high = T
        for iteration in 1:200
            middle = (low + high) / 2
            if moist_air_specific_humidity(air, p, T, :wet_bulb_temperature, middle) > x
                high = middle
            else
                low = middle
            end
        end
        wet_bulb = (low + high) / 2
        @test moist_air_specific_humidity(air, p, T, :wet_bulb_temperature, wet_bulb) ≈ x rtol = 1e-10
        # 포화를 넘는 지정은 x_ws에서 자른다.
        saturation = moist_air_specific_humidity(air, p, T, :relative_humidity, 1.0)
        @test moist_air_specific_humidity(air, p, T, :relative_humidity, 1.5) == saturation
        @test moist_air_specific_humidity(air, p, T, :specific_humidity, 0.5) == saturation
        @test saturation ≈ chamber_saturation_humidity(air, p, T, 1.0) rtol = 1e-13

        # Simscape 기록 (simscape_moist_air_basic.m의 P1): 유량이 0인 저장조 8개의 비습도를 Moisture & Trace Gas Sensor로 쟀다.
        # 지정 다섯 가지, RH_ws < 1, 얼음 가지 (260 K)를 덮는다. 같은 물성 표이므로 반올림 수준에서 같다.
        probe_cases = (
            (1.2e5, 305.0, :relative_humidity, 0.6, 1.0),
            (1.2e5, 305.0, :mole_fraction, 0.02, 1.0),
            (1.2e5, 305.0, :humidity_ratio, 0.012, 1.0),
            (1.2e5, 305.0, :wet_bulb_temperature, 298.0, 1.0),
            (0.9e5, 280.0, :relative_humidity, 0.75, 0.8),
            (0.9e5, 280.0, :wet_bulb_temperature, 279.0, 0.9),
            (1.2e5, 305.0, :specific_humidity, 0.014, 0.95),
            (2e5, 260.0, :relative_humidity, 0.7, 1.0),
        )
        probe = moist_air_basic_record("P1")
        for (k, (probe_p, probe_T, spec, value, saturation_humidity)) in enumerate(probe_cases)
            computed = moist_air_specific_humidity(air, probe_p, probe_T, spec, value; saturation_humidity)
            @test computed ≈ probe.outputs[k, end] rtol = 1e-13
        end
    end

    @testset "4. 부품 야코비안" begin
        h(T, x) = NuriNetwork.moist_air_enthalpy(air, T, x)
        two_ports = [1.3e5, 305.0, 0.01, 1.0e5, 300.0, 0.008]
        reverse_ports = [1.0e5, 300.0, 0.008, 1.3e5, 305.0, 0.01]

        # 국부 조임: 막힌 흐름과 막히지 않은 흐름, 두 방향.
        # 내부 미지수 (ṁ, Φ, ṁ_w, ht_I, x_w,I, p_R, T_R, T_A, T_B).
        restriction = LocalRestrictionMA(; maximum_area_m2=2e-5, area_m2=1e-3)
        choked_ports = [3e5, 305.0, 0.01, 1e5, 300.0, 0.008]
        for (ports, flow, p_R) in ((choked_ports, 4e-3, 1.6e5), (two_ports, 3e-3, 1.1e5))
            internals = [flow, flow * h(305, 0.01), flow * 0.01, h(305, 0.01), 0.0099, p_R, 290.0, 304.0, 303.0]
            @test isempty(gas_component_mismatches(restriction, ports, internals; inputs=[1.5e-5]))
            mirrored = [-flow, -flow * h(305, 0.01), -flow * 0.01, h(305, 0.01), 0.0099, p_R, 290.0, 303.0, 304.0]
            swapped = [ports[4:6]; ports[1:3]]
            @test isempty(gas_component_mismatches(restriction, swapped, mirrored; inputs=[1.5e-5]))
        end

        # 유동 저항 (K₂와 K₁), 두 방향.
        for resistance in (FlowResistanceMA(; nominal_pressure_drop_Pa=2e4, nominal_mass_flow_kg_s=0.01),
                FlowResistanceMA(; nominal_pressure_drop_Pa=3e4, nominal_mass_flow_kg_s=5e-3, nominal_density_kg_m3=1.2))
            for (ports, flow) in ((two_ports, 0.01), (reverse_ports, -0.01))
                internals = [flow, flow * 6e4, flow * 0.009, h(303, 0.009), 0.009]
                @test isempty(gas_component_mismatches(resistance, ports, internals))
            end
        end

        # 저장조 (압력, 온도, 상대 습도 입력), 두 방향.
        reservoir = ReservoirMA(; pressure_input=true, temperature_input=true, humidity_input=true, area_m2=1e-3)
        for flow in (2e-3, -2e-3)
            @test isempty(gas_component_mismatches(reservoir, [1.2e5, 305.0, 0.01], [flow, flow * 6e4, flow * 0.01];
                inputs=[1.2e5, 310.0, 0.4]))
        end

        # 2포트 체적실과 열 포트. 포트 (p, T, x)×2, T_H. 내부 미지수 포트마다 (ṁ, Φ, ṁ_w), Q. 상태 (p, T, x_w).
        chamber = ConstantVolumeChamberMA(; volume_m3=1e-3, port_count=2, area_A_m2=1e-3, area_B_m2=8e-4)
        internals = [2e-3, 120.0, 2e-5, -1e-3, -60.0, -1e-5, 10.0]
        @test isempty(gas_component_mismatches(chamber, [1.1e5, 305.0, 0.012, 1.1e5, 300.0, 0.01, 320.0], internals;
            states=[1.1e5, 302.0, 0.011]))

        # 유량 센서 (선형 통과 식).
        @test isempty(gas_component_mismatches(FlowRateSensorMA(), [1.1e5, 300.0, 0.01, 1.1e5, 300.0, 0.01],
            [0.01, 600.0, 1e-4]))
    end

    @testset "5. 닫힌 체적실의 보존 (응결 없음)" begin
        # 막힌 체적실에 Q = 20 W. ρ와 x_w는 일정하다. 에너지 식은 Ṫ (c_p − R) ρ V = Q이고 c_p는 한 칸 (298.15–303.15 K)에서
        # T의 1차식 c₀ + s (T − 300)이다. 그래서 (c₀ − R)(T − 300) + s (T − 300)²/2 = Q t/(ρ V)이고 p = ρ R T다.
        network = PhysicalNetwork()
        chamber = ConstantVolumeChamberMA(; volume_m3=2e-3, initial_pressure_Pa=1.5e5, initial_temperature_K=300,
            humidity_spec=:specific_humidity, initial_humidity=0.01)
        add_component!(network, "chamber", chamber, "a", "h")
        add_component!(network, "cap", CapMA(), "a")
        add_component!(network, "heater", HeatFlowRateSource(; heat_flow_W=20), "ground", "h")
        ground_sensor = PressureTemperatureSensorMA(; reference=:difference, temperature=true)
        add_component!(network, "ground_sensor", ground_sensor, "a", "ground")
        t, outputs = moist_air_outputs(network; t_end=0.2, n_steps=4)
        R = moist_air_gas_constant(air, 0.01)
        density = 1.5e5 / (R * 300)
        c0 = moist_air_specific_heat(air, 300.0, 0.01)
        slope = moist_air_specific_heat(air, 301.0, 0.01) - c0
        energy = 20 * t[end] / (density * 2e-3)
        rise = 2 * energy / ((c0 - R) + sqrt((c0 - R)^2 + 2 * slope * energy))
        @test 300 + rise < 303.15
        @test outputs[3, end] ≈ 300 + rise rtol = 1e-10
        @test outputs[2, end] ≈ density * R * (300 + rise) rtol = 1e-10
        @test outputs[5, end] ≈ 0.01 rtol = 1e-12
        @test outputs[1, end] == 0
        # 절대 기준 (절점 "ground", 위치량 모두 0)과의 차이는 절대값과 같다.
        @test outputs[11, end] == outputs[2, end]
        @test outputs[12, end] == outputs[3, end]
    end

    @testset "6. 닫힌 체적실 냉각과 응결" begin
        # 거의 포화된 체적실을 온도 원천 (280 K)으로 식힌다. 응결이 시작한 뒤 x_w는 x_ws(T) 위 0.01 x_ws 안에 붙는다.
        # 건공기 질량 ρ (1 − x_w) V는 일정하고, 수증기 질량 감소는 응결수 ∫W dt와 같다.
        network = PhysicalNetwork()
        chamber = ConstantVolumeChamberMA(; volume_m3=1e-3, initial_pressure_Pa=1e5, initial_temperature_K=300,
            initial_humidity=0.95, condensation_time_constant_s=0.05)
        add_component!(network, "chamber", chamber, "a", "h")
        add_component!(network, "cap", CapMA(), "a")
        add_component!(network, "wall", ThermalResistance(; resistance_K_W=2.0), "h", "s")
        add_component!(network, "source", TemperatureSource(; temperature_K=280), "s")
        n_steps = 2000
        t, outputs = moist_air_outputs(network; t_end=4.0, n_steps, rtol=1e-10, atol=1e-13)
        p = outputs[2, :]
        T = outputs[3, :]
        x = outputs[5, :]
        density = p ./ (moist_air_gas_constant.(Ref(air), x) .* T)
        dry_mass = density .* (1 .- x) .* 1e-3
        vapor_mass = density .* x .* 1e-3
        @test maximum(abs.(dry_mass .- dry_mass[1])) / dry_mass[1] < 1e-9
        W = outputs[1, :]
        @test maximum(W) > 0
        condensed = sum((W[1:(end - 1)] .+ W[2:end]) ./ 2 .* diff(t))
        @test vapor_mass[1] - vapor_mass[end] ≈ condensed rtol = 1e-4
        saturation = chamber_saturation_humidity.(Ref(air), p[end], T[end], 1.0)
        @test 0 <= x[end] - saturation <= 0.01 * saturation
        @test outputs[4, end] > 0.99
    end

    @testset "7. 독립 기준해" begin
        for name in MOIST_AIR_BASIC_MODELS
            system = build_moist_air_basic_system(name)
            reference = moist_air_basic_record(name; simscape=false)
            limits = getproperty(MOIST_AIR_BASIC_REFERENCE_LIMITS, Symbol(name))
            t_end = getproperty(MOIST_AIR_BASIC_END_S, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_moist_air(system, method_type, t_end)
                @test moist_air_basic_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "8. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "moist_air_basic.toml")
        expected = simulate_moist_air(build_moist_air_basic_system("MA2"), BDF, 4.0)
        @test run_case(load_case(example_path)) == expected

        mktempdir() do directory
            case_path = joinpath(directory, "moist_air.toml")
            write(case_path, moist_air_case_text(MOIST_AIR_MA2_COMPONENTS))
            @test run_case(load_case(case_path)) == expected

            invalid_volume = replace(MOIST_AIR_MA2_COMPONENTS, "volume = 1e-3" => "volume = 0.0")
            write(case_path, moist_air_case_text(invalid_volume))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_air = replace(MOIST_AIR_MA2_COMPONENTS, "D_w = 30e-6" => "D_w = -1.0")
            write(case_path, moist_air_case_text(invalid_air))
            @test_throws ArgumentError run_case(load_case(case_path))

            invalid_spec = replace(MOIST_AIR_MA2_COMPONENTS, "humidity_spec = \"wet_bulb_temperature\"" =>
                "humidity_spec = \"dew_point\"")
            write(case_path, moist_air_case_text(invalid_spec))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
