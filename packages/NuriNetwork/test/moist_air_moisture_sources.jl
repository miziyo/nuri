# 습공기 체적실 습기 원천과 S 포트, Moisture Source, Trace Gas Source (작업 059e3b)를 검증한다:
# 원천 유량 식, 닫힌 체적실의 보존, 상수 모드와 S 포트의 일치, 매개변수 검사, 야코비안, 독립 기준해 MA5, 사례 파일.
# moist_air_basic.jl의 도우미 (simulate_moist_air, moist_air_outputs, MoistAirBasicFixtures)와
# gas_basic.jl의 gas_component_mismatches를 쓴다.

import NuriNetwork: moisture_source_inflow, condensed_water_enthalpy, port_domains, component_internals, component_inputs

# 포트 A를 막은 닫힌 체적실 (0.01 m³, 1e5 Pa, 300 K, RH 0.3)과 습기 원천. `source_port = true`이면 S 포트에
# 상수 Moisture Source를 잇고, 아니면 체적실의 상수 모드를 쓴다.
function moist_air_closed_chamber(; source_port, temperature_spec=:specified, vapor_from_liquid=false,
        atmospheric_temperature_K=293.15)
    settings = (moisture_mass_flow_kg_s=2e-5, moisture_temperature_K=310.0)
    network = PhysicalNetwork()
    add_component!(network, "properties", MoistAirPropertiesMA(; atmospheric_temperature_K), "n1")
    add_component!(network, "cap", CapMA(), "n1")
    initial = (volume_m3=0.01, port_count=1, area_A_m2=1e-3, initial_pressure_Pa=1e5, initial_temperature_K=300.0,
        humidity_spec=:relative_humidity, initial_humidity=0.3)
    if source_port
        chamber = ConstantVolumeChamberMA(; initial..., moisture_trace_gas_source=:controlled)
        add_component!(network, "chamber", chamber, "n1", "h", "s")
        source = MoistureSourceMA(; source_type=:constant, vapor_from_liquid, temperature_spec, settings...)
        add_component!(network, "moisture_source", source, "s")
        add_component!(network, "trace_gas_source", TraceGasSourceMA(; source_type=:constant), "s")
        return network
    end
    chamber = ConstantVolumeChamberMA(; initial..., moisture_trace_gas_source=:constant, vapor_from_liquid,
        moisture_temperature_spec=temperature_spec, settings...)
    add_component!(network, "chamber", chamber, "n1", "h")
    return network
end

@testset "습공기 습기 원천 (MA)" begin
    air = DEFAULT_MOIST_AIR

    @testset "1. 원천 유량 식" begin
        # 더함: 습기 온도의 엔탈피.
        vapor, energy = moisture_source_inflow(air, 1e-4, 330.0, 300.0)
        @test vapor == 1e-4
        @test energy ≈ 1e-4 * water_vapor_enthalpy(air, 330.0) rtol = 1e-15
        # 뺌: 체적실 온도의 엔탈피.
        vapor, energy = moisture_source_inflow(air, -1e-4, 330.0, 300.0)
        @test vapor == -1e-4
        @test energy ≈ -1e-4 * water_vapor_enthalpy(air, 300.0) rtol = 1e-15
        # 액체에서 증발: h_w − h_vap.
        vapor, energy = moisture_source_inflow(air, 1e-4, 330.0, 300.0; vapor_from_liquid=true)
        @test energy ≈ 1e-4 * condensed_water_enthalpy(air, 330.0) rtol = 1e-15
        @test energy < 1e-4 * water_vapor_enthalpy(air, 330.0)
        # 물방울 원천: 물방울 모델이 없으므로 0.
        @test moisture_source_inflow(air, 1e-4, 330.0, 300.0; vapor=false) == (0.0, 0.0)
    end

    @testset "2. 닫힌 체적실의 보존" begin
        t_end = 2.0
        t, outputs = moist_air_outputs(moist_air_closed_chamber(; source_port=false); t_end, n_steps=4, rtol=1e-12,
            atol=1e-15)
        R_a = air.dry_air_gas_constant_J_kgK
        R_w = air.vapor_gas_constant_J_kgK
        # 출력 F = [p, T, RH, x_w, …] (출력 2~10).
        function contents(column)
            p = outputs[2, column]
            T = outputs[3, column]
            x_w = outputs[5, column]
            mass = p * 0.01 / (moist_air_gas_constant(air, x_w) * T)
            vapor = x_w * mass
            energy = (1 - x_w) * mass * (dry_air_enthalpy(air, T) - R_a * T) +
                x_w * mass * (water_vapor_enthalpy(air, T) - R_w * T)
            return mass, vapor, energy
        end
        mass_0, vapor_0, energy_0 = contents(1)
        mass_1, vapor_1, energy_1 = contents(size(outputs, 2))
        added = 2e-5 * t_end
        # 응결이 없다 (W = 0).
        @test maximum(abs, outputs[1, :]) == 0
        @test mass_1 - mass_0 ≈ added rtol = 1e-9
        @test vapor_1 - vapor_0 ≈ added rtol = 1e-9
        # 체적실 에너지 식은 c_p 표 (3점 차분)를 쓰고 u는 h 표의 선형 보간이다. 둘이 정확히 맞지 않아서
        # 내부 에너지 합의 변화는 3e-5 정도 다르다 (Simscape 식과 같음). 질량과 수증기는 정확하다.
        @test energy_1 - energy_0 ≈ added * water_vapor_enthalpy(air, 310.0) rtol = 1e-4
    end

    @testset "3. 상수 모드와 S 포트의 일치, 대기 온도의 매개변수 연결" begin
        for (temperature_spec, vapor_from_liquid) in ((:specified, false), (:atmospheric, true))
            # T_atm = 305 K: S 포트의 원천은 체적실의 습공기 묶음에서 물성을 받아야 같은 답을 낸다.
            settings = (; temperature_spec, vapor_from_liquid, atmospheric_temperature_K=305.0)
            _, internal = moist_air_outputs(moist_air_closed_chamber(; source_port=false, settings...); t_end=1.0,
                n_steps=4)
            _, port = moist_air_outputs(moist_air_closed_chamber(; source_port=true, settings...); t_end=1.0,
                n_steps=4)
            @test port ≈ internal rtol = 1e-12
        end
        # 기본 T_atm (293.15 K)과는 다르다.
        _, default = moist_air_outputs(moist_air_closed_chamber(; source_port=true, temperature_spec=:atmospheric);
            t_end=1.0, n_steps=4)
        _, changed = moist_air_outputs(moist_air_closed_chamber(; source_port=true, temperature_spec=:atmospheric,
            atmospheric_temperature_K=305.0); t_end=1.0, n_steps=4)
        @test changed[3, end] > default[3, end]
    end

    @testset "4. 매개변수 검사" begin
        @test_throws ArgumentError ConstantVolumeChamberMA(; moisture_trace_gas_source=:variable)
        @test_throws ArgumentError ConstantVolumeChamberMA(; moisture_source_spec=:water_ice)
        @test_throws ArgumentError ConstantVolumeChamberMA(; vapor_from_liquid=1)
        @test_throws ArgumentError ConstantVolumeChamberMA(; moisture_temperature_K=0)
        @test_throws ArgumentError ConstantVolumeChamberMA(; trace_gas_temperature_spec=:fixed)
        @test_throws ArgumentError MoistureSourceMA(; source_type=:variable)
        @test_throws ArgumentError MoistureSourceMA(; temperature_spec=:fixed)
        @test_throws ArgumentError MoistureSourceMA(; moisture_temperature_K=-1)
        @test_throws ArgumentError TraceGasSourceMA(; trace_gas_temperature_K=0)
        # 포트와 입력 개수.
        @test length(port_domains(ConstantVolumeChamberMA(; moisture_trace_gas_source=:controlled))) == 6
        @test length(port_domains(ConstantVolumeChamberMA(; moisture_trace_gas_source=:constant))) == 4
        @test component_internals(ConstantVolumeChamberMA(; moisture_trace_gas_source=:controlled)) == 6
        @test component_inputs(MoistureSourceMA()) == 2
        @test component_inputs(MoistureSourceMA(; source_type=:constant)) == 0
        @test component_inputs(TraceGasSourceMA()) == 2
        @test parameter_domain(MoistAirSourceEnergy) === MoistAir
    end

    @testset "5. 야코비안" begin
        source = MoistureSourceMA(; vapor_from_liquid=true)
        # 뺌 (M < 0)은 S 절점 온도에 따른다. 표 절점에서 뗀 온도를 쓴다.
        for added in (-1.3e-4, 1.1e-4)
            @test isempty(gas_component_mismatches(source, [301.7, 0.012], Float64[]; inputs=[added, 318.4]))
        end
        chamber = ConstantVolumeChamberMA(; port_count=1, area_A_m2=1e-3, moisture_trace_gas_source=:controlled)
        ports = [1.02e5, 301.3, 0.011, 299.7, 301.9, 0.0105]
        internals = [2.1e-4, 6.3, 2.2e-6, 4.1, 1.7, 3.1e-6]
        @test isempty(gas_component_mismatches(chamber, ports, internals; states=[1.01e5, 302.3, 0.0108]))
    end

    @testset "6. 독립 기준해 MA5" begin
        system = build_moist_air_moisture_system()
        reference = moist_air_basic_record("MA5"; simscape=false)
        for (i, method_type) in enumerate((DormandPrince, BDF, NDF))
            result = simulate_moist_air(system, method_type, 4.0)
            outputs = result.outputs["net"]
            @test moist_air_basic_relative_error(outputs, reference.outputs) <=
                MOIST_AIR_MOISTURE_REFERENCE_LIMITS[i][3]
        end
    end

    @testset "7. 사례 파일과 API의 일치" begin
        example_path = joinpath(REPO, "examples", "system", "moist_air_moisture_sources.toml")
        expected = simulate_moist_air(build_moist_air_moisture_system(), BDF, 4.0)
        @test run_case(load_case(example_path)) == expected
        mktempdir() do directory
            case_path = joinpath(directory, "moist_air_moisture_sources.toml")
            text = read(example_path, String)
            write(case_path, replace(text, "moisture_trace_gas_source = \"constant\"" =>
                "moisture_trace_gas_source = \"variable\""))
            @test_throws ArgumentError run_case(load_case(case_path))
            write(case_path, replace(text, "vapor_from_liquid = true" => "vapor_from_liquid = 1"))
            @test_throws ArgumentError run_case(load_case(case_path))
        end
    end
end
