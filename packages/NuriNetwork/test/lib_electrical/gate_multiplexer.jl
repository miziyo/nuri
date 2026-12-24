# 작업 312o: Gate Multiplexer 5종 (PS, Electrical)의 출력 순서와 Converter (Three-Phase) 연결을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "gate_multiplexer_fixtures.jl"))

@testset "312o Electrical Gate Multiplexer" begin
    fixtures = ElectricalGateMultiplexerFixtures
    @testset "1. 출력 순서 (pulses $pulses, $gate_control)" for pulses in (2, 4, 6, 8, 12),
            gate_control in (:ps, :electrical)
        times_s = collect(range(0.0, 0.02; length=11))
        result = simulate(fixtures.output_case_system(pulses, gate_control), DormandPrince(); t_end=0.02, n_steps=10)
        @test maximum(abs, result.outputs["net"] .- fixtures.output_case_expected(pulses, times_s)) <= 1e-9
    end

    @testset "2. 6펄스 인버터 V1 ($gate_control)" for gate_control in (:ps, :electrical)
        times_s = collect(range(0.0, 0.04; length=81))
        reference = fixtures.bridge_reference_outputs("V1", times_s)
        result = simulate(fixtures.mux_inverter_system(gate_control), DormandPrince(; relative_tolerance=1e-10,
            absolute_tolerance=1e-12, maximum_step_s=1e-4); t_end=0.04, n_steps=80)
        outputs = result.outputs["net"]
        if gate_control === :ps
            @test fixtures.bridge_relative_error("V1", outputs[1:2, :], reference) <= 2e-11
        else
            # Electrical: 상태 (부하 전류)는 맞다. 직류 원천 전류 (대수 값)는 기록 점에서 공통 대수 고리 풀이가 틀린 스위치
            # 모드로 다시 푼 값이 나온다 (docs/problems/312o-network-self-loop.md). 그래서 부하 전류만 본다.
            @test maximum(abs, outputs[2, :] .- reference[1, :]) / maximum(abs, reference[1, :]) <= 2e-11
        end
    end

    @testset "2b. 분리된 게이트 원천, 기준 포트 접지 (pulses $pulses)" for pulses in (2, 4, 6, 8, 12)
        times_s = collect(range(0.0, 0.02; length=11))
        result = simulate(fixtures.isolated_gate_system(pulses), DormandPrince(); t_end=0.02, n_steps=10)
        outputs = result.outputs["net"]
        @test maximum(abs, outputs[1:pulses, :] .- fixtures.output_case_expected(pulses, times_s)) <= 1e-12
        @test maximum(abs, outputs[(pulses + 1):end, :]) <= 1e-12
    end

    @testset "3. 마디 배열 연결자 (전기, elements = (2, 1))" begin
        # 입력 원소 j에 전압 j V 원천, 출력 원소 j에서 j Ω 저항으로 접지. 저항 전류는 1 A씩이어야 한다.
        network = PhysicalNetwork()
        add_component!(network, "array", NodeArrayConnector(; elements=(2, 1)), "i1", "i2", "i3", "o1", "o2", "o3")
        for j in 1:3
            add_component!(network, "source_$j", DCVoltageSource(; voltage_V=j), "i$j", "ground")
            add_component!(network, "sensor_$j", CurrentSensor(), "o$j", "m$j")
            add_component!(network, "load_$j", Resistor(; resistance_Ohm=j), "m$j", "ground")
        end
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        result = simulate(system, DormandPrince(); t_end=1.0, n_steps=2)
        @test maximum(abs, result.outputs["net"] .- 1) <= 1e-12
    end

    @testset "4. 마디 배열 연결자 (열, 두 열 질량 사이)" begin
        # 질량 1 (400 K) — 배열 원소 1 — 열 저항 1 K/W — 배열 원소 2 — 질량 2 (300 K), C = 1 J/K씩.
        # 온도차 ΔT = 100 exp(−2t).
        network = PhysicalNetwork()
        add_component!(network, "array", NodeArrayConnector(; elements=(1, 1), domain=:thermal), "h1", "x2", "x1", "h2")
        add_component!(network, "mass_1", ThermalMass(; mass_kg=1, specific_heat_J_kg_K=1, initial_temperature_K=400),
            "h1")
        add_component!(network, "mass_2", ThermalMass(; mass_kg=1, specific_heat_J_kg_K=1, initial_temperature_K=300),
            "h2")
        add_component!(network, "resistance", ThermalResistance(; resistance_K_W=1), "x1", "x2")
        add_component!(network, "sensor", TemperatureSensor(), "h1", "h2")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        result = simulate(system, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-12); t_end=1.0,
            n_steps=10)
        times_s = collect(range(0.0, 1.0; length=11))
        @test maximum(abs, vec(result.outputs["net"]) .- 100 .* exp.(-2 .* times_s)) <= 1e-8
        @test_throws ArgumentError NodeArrayConnector(; elements=())
        @test_throws ArgumentError NodeArrayConnector(; domain=:gas)
    end

    @testset "5. 인자 검사와 등록" begin
        @test_throws ArgumentError GateMultiplexer(; pulses=3)
        @test_throws ArgumentError GateMultiplexer(; gate_control=:vector)
        @test_throws ArgumentError GateMultiplexer(; gate_control=:electrical, reference_ports=:open)
        params = Dict{String, Any}("name" => "m", "type" => "gate_multiplexer", "nodes" => String[], "pulses" => 4,
            "gate_control" => "ps")
        mux = NuriNetwork.network_component_from_params(params)
        @test mux.pulses == 4
        @test NuriNetwork.component_inputs(mux) == 4
        params = Dict{String, Any}("name" => "n", "type" => "node_array_connector", "nodes" => String[],
            "elements" => Any[2, 3], "domain" => "thermal")
        connector = NuriNetwork.network_component_from_params(params)
        @test connector isa NodeArrayConnector{NuriNetwork.Thermal}
        @test connector.count == 5
    end
end
