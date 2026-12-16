# 습공기 압력 원천, 유량 원천, 수분 분리기 (작업 059e3a)를 검증한다: Simscape 정적 기록 P3, 분리기 균형,
# 매개변수 검사, 야코비안, 독립 기준해 MA4, 사례 파일.
# moist_air_basic.jl의 도우미 (simulate_moist_air, moist_air_outputs, MoistAirBasicFixtures)와
# gas_basic.jl의 gas_component_mismatches를 쓴다.

# P3의 저장조 (p_a [Pa], T_a [K], RH_a, p_b, T_b, RH_b). benchmarks/matlab/moist_air_basic_models.m의 P3와 같다.
const MOIST_AIR_P3_FORWARD = (1.2e5, 300.0, 0.5, 1.0e5, 320.0, 0.3)

# P3의 장치 10개 (장치, 저장조, 분리기 여부).
function moist_air_p3_devices()
    areas = (area_A_m2=1e-3, area_B_m2=1e-3)
    volumetric = (source_type=:constant, flow_type=:volumetric)
    separator = (nominal_pressure_drop_Pa=1e4, nominal_mass_flow_kg_s=0.05, area_m2=1e-3)
    forward = MOIST_AIR_P3_FORWARD
    return (
        (PressureSourceMA(; source_type=:constant, pressure_differential_Pa=2e4, areas...), forward, false),
        (PressureSourceMA(; source_type=:constant, pressure_differential_Pa=-3e4, areas...), forward, false),
        (PressureSourceMA(; source_type=:constant, pressure_differential_Pa=1e4, power_spec=:none, areas...), forward,
            false),
        (FlowRateSourceMA(; source_type=:constant, mass_flow_kg_s=0.02, areas...), forward, false),
        (FlowRateSourceMA(; source_type=:constant, mass_flow_kg_s=-0.02, areas...), forward, false),
        (FlowRateSourceMA(; volumetric..., volumetric_flow_m3_s=0.01, power_spec=:none, areas...), forward, false),
        (FlowRateSourceMA(; volumetric..., volumetric_flow_conditions=:actual, volumetric_flow_m3_s=0.005,
            power_spec=:none, areas...), forward, false),
        (FlowRateSourceMA(; volumetric..., volumetric_flow_conditions=:actual, volumetric_flow_m3_s=-0.01, areas...),
            forward, false),
        (MoistureSeparatorMA(; vapor_condensed=false, separator...), forward, true),
        (MoistureSeparatorMA(; vapor_condensed=true, nominal_density_kg_m3=1.2, separator...),
            (0.95e5, 290.0, 0.7, 1.2e5, 330.0, 0.4), true),
    )
end

# P3 망: 갈래 k는 저장조 a_k → 유량 센서 → 장치 → 유량 센서 → 유동 저항 → 저장조 b_k, 장치 출구에 압력·온도 센서.
function moist_air_p3_network()
    reservoir(p, T, RH) = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=p, temperature_spec=:specified,
        reservoir_temperature_K=T, humidity_spec=:relative_humidity, humidity_value=RH)
    sensor() = FlowRateSensorMA(; volumetric_flow=true, energy_flow=true, vapor_flow=true)
    network = PhysicalNetwork()
    add_component!(network, "properties", MoistAirPropertiesMA(), "a1")
    for (k, (device, conditions, _)) in enumerate(moist_air_p3_devices())
        add_component!(network, "inlet$k", reservoir(conditions[1], conditions[2], conditions[3]), "a$k")
        add_component!(network, "sensor_in$k", sensor(), "a$k", "m$k")
        add_component!(network, "device$k", device, "m$k", "o$k")
        add_component!(network, "sensor_out$k", sensor(), "o$k", "q$k")
        resistance = FlowResistanceMA(; nominal_pressure_drop_Pa=1e4, nominal_mass_flow_kg_s=0.05, area_m2=1e-3)
        add_component!(network, "resistance$k", resistance, "q$k", "b$k")
        add_component!(network, "outlet$k", reservoir(conditions[4], conditions[5], conditions[6]), "b$k")
        add_component!(network, "node$k", PressureTemperatureSensorMA(; temperature=true), "o$k")
        if k > 1
            add_component!(network, "link$k", InfiniteFlowResistanceMA(), "a$(k - 1)", "a$k")
        end
    end
    return network
end

@testset "습공기 원천과 분리기 (MA)" begin
    _, p3_outputs = moist_air_outputs(moist_air_p3_network())
    p3 = p3_outputs[:, end]

    @testset "1. Simscape 정적 기록 P3" begin
        record = moist_air_basic_record("P3")
        @test length(p3) == 104
        # 같은 물성 표다. 0인 기록 (분리기의 물방울 출력)은 절대 오차로 본다.
        for i in eachindex(p3)
            expected = record.outputs[i, end]
            if expected == 0
                @test abs(p3[i]) <= 1e-15
            else
                @test p3[i] ≈ expected rtol = 1e-12
            end
        end
    end

    @testset "2. 균형" begin
        # 갈래별 출력: 센서 1 (ṁ, V̇, Φ, ṁ_w), [분리기 W, D], 센서 2, 절점 (p, T).
        index = 0
        for (k, (_, _, separator)) in enumerate(moist_air_p3_devices())
            inlet = p3[(index + 1):(index + 4)]
            index += 4
            removed = 0.0
            if separator
                removed = p3[index + 1]
                index += 2
            end
            outlet = p3[(index + 1):(index + 4)]
            index += 6
            # 질량과 수증기: 원천은 보존하고 분리기는 W만큼 뺀다.
            @test inlet[1] - outlet[1] ≈ removed atol = 1e-15
            @test inlet[4] - outlet[4] ≈ removed atol = 1e-15
            if separator
                @test removed > 0
            end
            if k == 3
                # 일률 없음: 에너지가 보존된다.
                @test inlet[3] ≈ outlet[3] rtol = 1e-12
            end
            if k == 1
                # 등엔트로피 압축: 흐름에 일을 더한다.
                @test outlet[3] > inlet[3]
            end
        end
    end

    @testset "3. 매개변수 검사" begin
        @test_throws ArgumentError PressureSourceMA(; source_type=:fixed)
        @test_throws ArgumentError PressureSourceMA(; power_spec=:adiabatic)
        @test_throws ArgumentError PressureSourceMA(; area_A_m2=0)
        @test_throws ArgumentError FlowRateSourceMA(; flow_type=:molar)
        @test_throws ArgumentError FlowRateSourceMA(; volumetric_flow_conditions=:normal)
        @test_throws ArgumentError FlowRateSourceMA(; standard_relative_humidity=1.5)
        @test_throws ArgumentError FlowRateSourceMA(; standard_pressure_Pa=0)
        @test_throws ArgumentError MoistureSeparatorMA(; fraction_vapor_removed=1.5)
        @test_throws ArgumentError MoistureSeparatorMA(; fraction_droplets_removed=-0.1)
        @test_throws ArgumentError MoistureSeparatorMA(; nominal_density_kg_m3=-1)
        @test_throws ArgumentError MoistureSeparatorMA(; laminar_fraction=0)
        # 내부 미지수 개수: 6 (일률 없음), 8 (실제 조건 부피 유량), 10 (등엔트로피).
        @test component_internals(PressureSourceMA(; power_spec=:none)) == 6
        @test component_internals(FlowRateSourceMA(; flow_type=:volumetric, volumetric_flow_conditions=:actual,
            power_spec=:none)) == 8
        @test component_internals(FlowRateSourceMA()) == 10
    end

    @testset "4. 야코비안" begin
        ports = [1.2e5, 301.3, 0.012, 1.05e5, 312.7, 0.008]
        enthalpy = 3.4e4
        temperatures = [303.1, 311.4, 297.6, 318.2]
        for mass_flow in (0.013, -0.011)
            internals = [mass_flow, 420.0, -380.0, 1.4e-4, enthalpy, 0.011, temperatures...]
            @test isempty(gas_component_mismatches(PressureSourceMA(), ports, internals; inputs=[2e3]))
            source = FlowRateSourceMA(; flow_type=:volumetric, volumetric_flow_conditions=:actual)
            @test isempty(gas_component_mismatches(source, ports, internals; inputs=[sign(mass_flow) * 0.01]))
            source = FlowRateSourceMA(; flow_type=:volumetric, volumetric_flow_conditions=:actual, power_spec=:none)
            @test isempty(gas_component_mismatches(source, ports, internals[1:8]; inputs=[sign(mass_flow) * 0.01]))
            source = FlowRateSourceMA(; source_type=:constant, flow_type=:volumetric, power_spec=:none)
            @test isempty(gas_component_mismatches(source, ports, internals[1:6]))
        end
        for nominal_density in (0.0, 1.2)
            separator = MoistureSeparatorMA(; vapor_condensed=true, nominal_density_kg_m3=nominal_density)
            for flows in ((2.1e-4, -1.9e-4), (-2.3e-4, 2.5e-4))
                internals = [flows..., 7.1, -6.4, 2.4e-6, -2.2e-6, enthalpy, 0.011]
                @test isempty(gas_component_mismatches(separator, ports, internals))
            end
        end
    end

    @testset "5. 독립 기준해 MA4" begin
        system = build_moist_air_sources_system()
        reference = moist_air_basic_record("MA4"; simscape=false)
        for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
            result = simulate_moist_air(system, method_type, 4.0)
            outputs = result.outputs["net"]
            @test moist_air_basic_relative_error(outputs, reference.outputs) <= MOIST_AIR_SOURCES_REFERENCE_LIMITS[i][3]
        end
    end

    @testset "6. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "moist_air_sources.toml")
        expected = simulate_moist_air(build_moist_air_sources_system(), BDF, 4.0)
        @test run_case(load_case(example_path)) == expected
        mktempdir() do directory
            case_path = joinpath(directory, "moist_air_sources.toml")
            text = read(example_path, String)
            write(case_path, replace(text, "fraction_vapor_removed = 0.5" => "fraction_vapor_removed = 2.0"))
            @test_throws ArgumentError run_case(load_case(case_path))
            write(case_path, replace(text, "volumetric_flow_conditions = \"actual\"" =>
                "volumetric_flow_conditions = \"normal\""))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
