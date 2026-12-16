# 습공기 센서 3개와 Measurement Selector (작업 059e2)를 검증한다: Simscape 정적 기록 P2, 습구 온도,
# 매개변수 검사, 습구 온도 센서의 야코비안, 선택기, 독립 기준해 MA3, 사례 파일.
# moist_air_basic.jl의 도우미 (simulate_moist_air, moist_air_outputs, MoistAirBasicFixtures)와
# gas_basic.jl의 gas_component_mismatches를 쓴다.

import NuriNetwork: wet_bulb_specific_humidity, saturation_specific_humidity
using NuriSystem: MeasurementSelectorMA

# P2의 저장조 (압력 [Pa], 온도 [K], 습도 지정, 값). benchmarks/matlab/moist_air_basic_models.m의 P2와 같다.
const MOIST_AIR_P2_CASES = (
    (1.2e5, 305.0, :relative_humidity, 0.6),
    (0.9e5, 263.15, :relative_humidity, 0.8),
    (1e5, 300.0, :specific_humidity, 0.0),
    (2e5, 400.0, :relative_humidity, 0.3),
    (101325.0, 350.0, :mole_fraction, 0.2),
)
const MOIST_AIR_P2_THERMO = ((:property_tables, :mixture), (:reference_temperature_vapor, :mixture),
    (:reference_temperature_liquid, :mixture), (:property_tables, :dry_air))
const MOIST_AIR_P2_HUMIDITY = (:relative_humidity, :specific_humidity, :mole_fraction, :humidity_ratio,
    :wet_bulb_temperature)

# P2 망: 저장조 5개를 무한 저항으로 잇고 저장조마다 열역학 센서 4개, 수송 센서 1개, 습도 센서 5개를 단다.
function moist_air_p2_network()
    network = PhysicalNetwork()
    add_component!(network, "properties", MoistAirPropertiesMA(), "n1")
    for (k, (pressure, temperature, spec, value)) in enumerate(MOIST_AIR_P2_CASES)
        node = "n$k"
        reservoir = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=pressure, temperature_spec=:specified,
            reservoir_temperature_K=temperature, humidity_spec=spec, humidity_value=value)
        add_component!(network, "reservoir$k", reservoir, node)
        if k > 1
            add_component!(network, "link$k", InfiniteFlowResistanceMA(), "n$(k - 1)", node)
        end
        for (j, (reference, basis)) in enumerate(MOIST_AIR_P2_THERMO)
            sensor = ThermodynamicPropertiesSensorMA(; enthalpy=true, density=true, specific_heat=true, entropy=true,
                enthalpy_reference=reference, measurement_basis=basis)
            add_component!(network, "thermo$(k)_$j", sensor, node)
        end
        transport = TransportPropertiesSensorMA(; kinematic_viscosity=true, thermal_conductivity=true,
            prandtl_number=true)
        add_component!(network, "transport$k", transport, node)
        for (j, spec) in enumerate(MOIST_AIR_P2_HUMIDITY)
            add_component!(network, "humidity$(k)_$j", MoistureTraceGasSensorMA(; humidity_spec=spec), node)
        end
    end
    return network
end

@testset "습공기 센서와 선택기 (MA)" begin
    air = DEFAULT_MOIST_AIR

    @testset "1. Simscape 정적 기록 P2" begin
        _, outputs = moist_air_outputs(moist_air_p2_network())
        record = moist_air_basic_record("P2")
        @test size(outputs, 1) == 125
        # 같은 물성 표다. 0인 기록 (x_w = 0인 저장조의 습도)은 절대 오차로 본다.
        for i in axes(outputs, 1)
            expected = record.outputs[i, end]
            if expected == 0
                @test abs(outputs[i, end]) <= 1e-15
            else
                @test outputs[i, end] ≈ expected rtol = 1e-12
            end
        end
    end

    @testset "2. 습구 온도" begin
        # 포화 (T_w = T)에서 단열 포화 식은 포화 비습도를 준다.
        # 끓는점 아래의 점만 쓴다 (p_ws > p이면 포화 비습도가 1로 잘린다).
        for (p, T) in ((1e5, 300.0), (0.9e5, 263.15), (2e5, 380.0))
            @test wet_bulb_specific_humidity(air, p, T, T, 1.0) ≈ saturation_specific_humidity(air, p, T) rtol = 1e-12
        end
        # P2 저장조 1 (불포화): 센서의 T_w를 습구 온도 지정에 넣으면 같은 비습도로 돌아온다.
        _, outputs = moist_air_outputs(moist_air_p2_network())
        wet_bulb_K = outputs[25, end]
        specific = outputs[22, end]
        @test wet_bulb_K < 305
        @test moist_air_specific_humidity(air, 1.2e5, 305.0, :wet_bulb_temperature, wet_bulb_K) ≈ specific rtol = 1e-12
        # 과포화 (x_w > x_ws)에서는 T_w > T다.
        supersaturated = 1.05 * saturation_specific_humidity(air, 1e5, 300.0)
        # 습구 온도 식을 뉴턴 (중심 차분 기울기)으로 푼다.
        root = 300.0
        for _ in 1:60
            slope = (wet_bulb_specific_humidity(air, 1e5, 300.0, root + 1e-4, 1.0) -
                wet_bulb_specific_humidity(air, 1e5, 300.0, root - 1e-4, 1.0)) / 2e-4
            root -= (wet_bulb_specific_humidity(air, 1e5, 300.0, root, 1.0) - supersaturated) / slope
        end
        @test root > 300
        @test wet_bulb_specific_humidity(air, 1e5, 300.0, root, 1.0) ≈ supersaturated rtol = 1e-12
    end

    @testset "3. 매개변수 검사" begin
        @test_throws ArgumentError MoistureTraceGasSensorMA(; humidity=false)
        @test_throws ArgumentError MoistureTraceGasSensorMA(; humidity_spec=:dew_point)
        @test_throws ArgumentError MoistureTraceGasSensorMA(; saturation_humidity=0)
        @test_throws ArgumentError MoistureTraceGasSensorMA(; trace_gas_spec=:volume_fraction)
        @test_throws ArgumentError ThermodynamicPropertiesSensorMA(; density=false)
        @test_throws ArgumentError ThermodynamicPropertiesSensorMA(; enthalpy_reference=:triple_point)
        @test_throws ArgumentError ThermodynamicPropertiesSensorMA(; measurement_basis=:water)
        @test_throws ArgumentError TransportPropertiesSensorMA(; dynamic_viscosity=false)
        @test_throws ArgumentError MeasurementSelectorMA(; moisture_spec=:wet_bulb_temperature)
        @test_throws ArgumentError MeasurementSelectorMA(; trace_gas_spec=:volume_fraction)
        # 미량 기체와 물방울 출력은 0이다.
        sensor = MoistureTraceGasSensorMA(; humidity=false, trace_gas=true, water_droplets=true)
        network = PhysicalNetwork()
        add_component!(network, "reservoir", ReservoirMA(; humidity_value=0.5), "a")
        add_component!(network, "sensor", sensor, "a")
        _, outputs = moist_air_outputs(network)
        @test outputs[:, end] == [0.0, 0.0]
    end

    @testset "4. 습구 온도 센서의 야코비안" begin
        sensor = MoistureTraceGasSensorMA(; humidity_spec=:wet_bulb_temperature, saturation_humidity=0.9)
        # 표 절점 (5 K 간격)에서 떨어진 온도를 쓴다. 절점에서는 선형 보간의 꺾임 때문에 중심 차분이 맞지 않는다.
        for (ports, wet_bulb_K) in (([1.2e5, 305.6, 0.01], 295.7), ([0.9e5, 264.1, 0.001], 262.3),
                ([1e5, 300.6, 0.03], 302.2))
            @test isempty(gas_component_mismatches(sensor, ports, [wet_bulb_K]))
        end
    end

    @testset "5. Measurement Selector" begin
        F = collect(1.0:9.0)
        moisture = (relative_humidity=3, specific_humidity=4, mole_fraction=5, humidity_ratio=6)
        trace_gas = (mass_fraction=7, mole_fraction=8)
        for (moisture_spec, moisture_index) in pairs(moisture)
            for (trace_gas_spec, trace_gas_index) in pairs(trace_gas)
                selector = MeasurementSelectorMA(; moisture_spec, trace_gas_spec)
                @test F[selector.indices] == [1.0, 2.0, moisture_index, trace_gas_index, 9.0]
            end
        end
    end

    @testset "6. 독립 기준해 MA3" begin
        system = build_moist_air_sensors_system()
        reference = moist_air_basic_record("MA3"; simscape=false)
        for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
            result = simulate_moist_air(system, method_type, 4.0)
            outputs = moist_air_sensors_outputs(result)
            @test moist_air_basic_relative_error(outputs, reference.outputs) <= MOIST_AIR_SENSORS_REFERENCE_LIMITS[i][3]
        end
    end

    @testset "7. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "moist_air_sensors.toml")
        expected = simulate_moist_air(build_moist_air_sensors_system(), BDF, 4.0)
        @test run_case(load_case(example_path)) == expected
        mktempdir() do directory
            case_path = joinpath(directory, "moist_air_sensors.toml")
            text = read(example_path, String)
            write(case_path, replace(text, "enthalpy_reference = \"reference_temperature_liquid\"" =>
                "enthalpy_reference = \"triple_point\""))
            @test_throws ArgumentError run_case(load_case(case_path))
            write(case_path, replace(text, "moisture_spec = \"humidity_ratio\"" => "moisture_spec = \"dew_point\""))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
