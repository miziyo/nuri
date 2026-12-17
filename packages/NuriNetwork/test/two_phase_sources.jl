# 2상 유체 원천 (작업 059g3)을 검증한다: Simscape 정적 기록 P3, 물리 관계 (일률, 등엔트로피), 매개변수 검사,
# 독립 기준해 TP4와 TP5, 사례 파일.
# two_phase_basic.jl이 먼저 실행되어 TwoPhaseBasicFixtures와 도우미 (two_phase_outputs, simulate_two_phase)를 정의한다.

import NuriNetwork: component_internals

# 지정 압력 저장조 (면적 1e-3 m²)를 만든다.
two_phase_test_reservoir(pressure_Pa; keywords...) =
    Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=pressure_Pa, area_m2=1e-3, keywords...)

@testset "059g3. 2상 유체 원천" begin
    @testset "1. Simscape 정적 기록 P3" begin
        # simscape_two_phase_basic.m의 P3: 원천 가지 9개 (압력 원천 셋, 질량 유량 원천 셋, 부피 유량 원천 셋,
        # 등엔트로피 정방향·역방향과 일률 없음)의 ṁ, Φ. 같은 식과 물성 표이므로 반올림 수준에서 같다 (측정 6e-16).
        _, outputs = two_phase_outputs(two_phase_network_p3())
        record = two_phase_basic_record("P3")
        @test size(outputs, 1) == size(record.outputs, 1) == 18
        for i in axes(record.outputs, 1)
            @test outputs[i, end] ≈ record.outputs[i, end] rtol = 1e-12
        end
        # 가지 2 (압력 원천), 5 (질량 유량), 7 (부피 유량)은 흐름이 B에서 A로 간다 (등엔트로피 일률의 ṁ < 0 가지).
        @test outputs[3, end] < 0
        @test outputs[9, end] < 0
        @test outputs[13, end] < 0
    end

    @testset "2. 물리 관계" begin
        # 액체 펌프 (1e5 Pa, 300 K, Δp 2e5 Pa): 원천 양쪽 유량 센서의 Φ 차이가 일률 P다.
        # 등엔트로피이면 비압축 근사 P ≈ ṁ v Δp (측정 차이 6e-3), 일률 없음이면 P = 0이다.
        fluid = DEFAULT_TWO_PHASE_FLUID
        for power_spec in (:isentropic, :none)
            network = PhysicalNetwork()
            add_component!(network, "inlet", two_phase_test_reservoir(1e5; energy_spec=:temperature,
                reservoir_temperature_K=300.0), "a")
            add_component!(network, "sensor_in", FlowRateSensor2P(), "a", "s")
            pump = PressureSource2P(; source_type=:constant, pressure_differential_Pa=2e5, power_spec, area_A_m2=1e-3,
                area_B_m2=1e-3)
            add_component!(network, "pump", pump, "s", "t")
            add_component!(network, "sensor_out", FlowRateSensor2P(), "t", "b")
            resistance = FlowResistance2P(; nominal_pressure_drop_Pa=1e5, nominal_mass_flow_kg_s=0.005, area_m2=1e-3)
            add_component!(network, "resistance", resistance, "b", "c")
            add_component!(network, "outlet", two_phase_test_reservoir(2e5; energy_spec=:temperature,
                reservoir_temperature_K=300.0), "c")
            add_component!(network, "inlet_sensor", ThermodynamicPropertiesSensor2P(; density=false,
                specific_volume=true), "a")
            _, outputs = two_phase_outputs(network)
            mass_flow = outputs[1, end]
            power = outputs[4, end] - outputs[2, end]
            # 저항의 Δp = K₂ ṁ |ṁ| (층류 보정은 1e-6 수준): 출구 압력 3e5 Pa에서 2e5 Pa까지 1e5 Pa → ṁ ≈ ṁ_nom.
            @test mass_flow ≈ 0.005 rtol = 1e-5
            @test outputs[3, end] ≈ mass_flow rtol = 1e-14
            if power_spec === :isentropic
                @test power ≈ mass_flow * outputs[5, end] * 2e5 rtol = 1e-2
            else
                @test abs(power) <= 1e-12 * abs(outputs[2, end])
            end
        end
        # 증기 압축기 (2e5 Pa 과열 20 K → 5e5 Pa, 0.01 kg/s, 등엔트로피): 출구 절점 상태의 엔트로피가 입구와 같다
        # (포트 전도 항과 운동 에너지 차이만큼 다르다, 측정 1.1e-5). 출구 온도는 입구보다 높다.
        network = PhysicalNetwork()
        add_component!(network, "inlet", two_phase_test_reservoir(2e5; energy_spec=:superheating,
            reservoir_superheating_K=20.0), "a")
        compressor = FlowRateSource2P(; source_type=:constant, mass_flow_kg_s=0.01, area_A_m2=1e-3, area_B_m2=5e-4)
        add_component!(network, "compressor", compressor, "a", "b")
        add_component!(network, "outlet", two_phase_test_reservoir(5e5; energy_spec=:superheating,
            reservoir_superheating_K=10.0), "b")
        for node in ("a", "b")
            sensor = ThermodynamicPropertiesSensor2P(; temperature=true, density=false, entropy=true)
            add_component!(network, "sensor_" * node, sensor, node)
        end
        _, outputs = two_phase_outputs(network)
        @test outputs[4, end] ≈ outputs[2, end] rtol = 1e-4
        @test outputs[3, end] > outputs[1, end] + 50
        @test fluid.critical_pressure_Pa > 5e5
    end

    @testset "3. 매개변수 검사" begin
        @test_throws ArgumentError PressureSource2P(; area_A_m2=0)
        @test_throws ArgumentError PressureSource2P(; area_B_m2=-1e-3)
        @test_throws ArgumentError PressureSource2P(; source_type=:fixed)
        @test_throws ArgumentError PressureSource2P(; power_spec=:adiabatic)
        @test_throws ArgumentError FlowRateSource2P(; flow_type=:molar)
        @test_throws ArgumentError FlowRateSource2P(; area_A_m2=0)
        @test_throws ArgumentError FlowRateSource2P(; power_spec=:isothermal)
        # 내부 미지수: [ṁ, Φ_A, Φ_B, ht_I], 나가는 상태 둘 (부피 유량 또는 등엔트로피), 등엔트로피 들어오는 상태 둘.
        @test component_internals(PressureSource2P(; power_spec=:none)) == 4
        @test component_internals(PressureSource2P()) == 8
        @test component_internals(FlowRateSource2P(; power_spec=:none)) == 4
        @test component_internals(FlowRateSource2P(; flow_type=:volumetric, power_spec=:none)) == 6
        @test component_internals(FlowRateSource2P(; flow_type=:volumetric)) == 8
    end

    @testset "4. 독립 기준해 TP4, TP5" begin
        for name in ("TP4", "TP5")
            system = build_two_phase_basic_system(name)
            reference = two_phase_basic_record(name; simscape=false)
            limits = getproperty(TWO_PHASE_SOURCES_REFERENCE_LIMITS, Symbol(name))
            for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
                result = simulate_two_phase(system, method_type, getproperty(TWO_PHASE_BASIC_END_S, Symbol(name)))
                @test two_phase_basic_relative_error(result.outputs["net"], reference.outputs) <= limits[i][3]
            end
        end
    end

    @testset "5. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "two_phase_sources.toml")
        expected = simulate_two_phase(build_two_phase_basic_system("TP4"), BDF, 4.0)
        @test run_case(load_case(example_path)) == expected
        mktempdir() do directory
            text = read(example_path, String)
            case_path = joinpath(directory, "two_phase_sources.toml")
            write(case_path, replace(text, "flow_type = \"volumetric\"" => "flow_type = \"molar\""))
            @test_throws ArgumentError run_case(load_case(case_path))
            write(case_path, replace(text, "area_B = 0.002" => "area_B = 0.0"))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
