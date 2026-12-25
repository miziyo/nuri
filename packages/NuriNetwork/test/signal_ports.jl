# 부품의 입력과 출력 신호를 회로망의 절점으로 둔 `SignalPorts`의 해와 케이스 키를 검증한다.

@testset "신호 절점: 센서에서 원천으로 돌아오는 신호" begin
    # 1 V 원천 - 1 Ω - 절점 a - 1 Ω - 접지. 전압 센서의 v_a를 a와 접지 사이 전류 원천의 입력으로 준다.
    # i = v_a가 a에서 나가면 1 S 저항과 같으므로 v_a = 1/3 V다.
    function solve_feedback(connect_signal!)
        network = PhysicalNetwork()
        add_component!(network, "V", DCVoltageSource(voltage_V=1.0), "s", "ground")
        add_component!(network, "R1", Resistor(resistance_Ohm=1.0), "s", "a")
        add_component!(network, "R2", Resistor(resistance_Ohm=1.0), "a", "ground")
        connect_signal!(network)
        block = NetworkBlock(network)
        y = zeros(NuriSystem.n_outputs(block))
        NuriSystem.outputs!(y, block, Float64[], zeros(NuriSystem.n_inputs(block)), 0.0)
        return block, y
    end
    # 원천의 방향이 반대이면 1 S 저항이 −1 S가 된다: v_a = 1 V.
    voltages = map((("a", "ground"), ("ground", "a"))) do source_nodes
        block, y = solve_feedback() do network
            add_component!(network, "sensor", SignalPorts(VoltageSensor(), Int[], [1]), "a", "ground", "signal")
            add_component!(network, "source", SignalPorts(ControlledCurrentSource(), [1], Int[]), source_nodes..., "signal")
        end
        @test NuriSystem.n_inputs(block) == 0
        # 같은 회로의 원천에 그 값을 블록의 입력으로 주어도 해가 같다.
        plain, _ = solve_feedback() do network
            add_component!(network, "sensor", VoltageSensor(), "a", "ground")
            add_component!(network, "source", ControlledCurrentSource(), source_nodes...)
        end
        check = zeros(1)
        NuriSystem.outputs!(check, plain, Float64[], [y[1]], 0.0)
        @test check[1] ≈ y[1] rtol = 1e-12
        return y[1]
    end
    @test sort(collect(voltages)) ≈ [1 / 3, 1.0] rtol = 1e-12

    @test_throws ArgumentError SignalPorts(Resistor(), [1], Int[])
    @test_throws ArgumentError SignalPorts(VoltageSensor(), Int[], [2])
    @test_throws ArgumentError SignalPorts(PiecewiseLinearDiode(), Int[], Int[])
end

@testset "신호 절점의 야코비안은 중심 차분과 같다" begin
    # 습공기 국부 조임의 면적 신호와 압력·온도 센서. 값의 크기가 1e-5에서 1e5까지 섞여 있다.
    parts = (SignalPorts(LocalRestrictionMA(restriction_type=:variable), [1], Int[]),
        SignalPorts(PressureTemperatureSensorMA(temperature=true), Int[], [1, 2]))
    for part in parts
        nodes = length(NuriNetwork.port_domains(part))
        internals = NuriNetwork.component_internals(part)
        view = LocalView(collect(1:nodes), nodes+1:nodes+internals, 1:0, 1:0, 1:NuriNetwork.component_outputs(part), 1:0)
        z = zeros(nodes + internals)
        for (port, domain) in enumerate(NuriNetwork.port_domains(part))
            z[port] = NuriNetwork.nominal_across(domain)
        end
        z[nodes+1:end] .= NuriNetwork.initial_internals(part)
        if component_inputs(part.component) == 1
            z[1] = 1.2e5
            z[nodes] = 1e-4
        end
        residual(values) = (F = zeros(length(z)); NuriNetwork.evaluate!(F, NuriNetwork.NoJacobian(), part, view,
            NetworkPoint(values, Float64[], Float64[], 0.0), 0); F)
        J = zeros(length(z), length(z))
        NuriNetwork.evaluate!(zeros(length(z)), J, part, view, NetworkPoint(z, Float64[], Float64[], 0.0), 0)
        for column in eachindex(z)
            step = 1e-6 * max(abs(z[column]), 1e-3)
            shift = [i == column ? step : 0.0 for i in eachindex(z)]
            expected = (residual(z .+ shift) .- residual(z .- shift)) ./ (2 * step)
            scale = max.(1.0, abs.(expected))
            @test maximum(abs.(J[:, column] .- expected) ./ scale) < 1e-2
        end
    end
end

@testset "케이스의 input_nodes와 output_nodes" begin
    component(name, type, nodes; params...) = Dict{String, Any}("name" => name, "type" => type, "nodes" => nodes,
        (String(key) => value for (key, value) in params)...)
    params = Dict{String, Any}("name" => "net", "type" => "physical_network", "component" => [
        component("V", "dc_voltage_source", ["s", "ground"]; v0=1.0),
        component("R1", "resistor", ["s", "a"]; R=1.0),
        component("sensor", "voltage_sensor", ["a", "ground"]; output_nodes=["signal"]),
        component("source", "controlled_voltage_source", ["a", "ground"]; input_nodes=[""]),
    ])
    block = NuriNetwork.physical_network_from_params(params)
    @test NuriSystem.n_inputs(block) == 1    # 빈 이름은 블록의 입력으로 남는다.
    y = zeros(1)
    NuriSystem.outputs!(y, block, Float64[], [0.25], 0.0)
    @test y == [0.25]
    params["component"][3]["output_nodes"] = [1]
    @test_throws "output_nodes must be an array of node names" NuriNetwork.physical_network_from_params(params)
end

@testset "압력 조절기가 여는 고압 밸브의 시작 순간" begin
    # 70 MPa 미량 기체 탱크 - 밸브 - 1기압 관. 면적은 밸브 뒤 압력이 161.3 kPa에 이르면 0이다. 16 Pa만 낮아도 1e-8 m²가 열린다.
    component(name, type, nodes; params...) = Dict{String, Any}("name" => name, "type" => type, "nodes" => nodes,
        (String(key) => value for (key, value) in params)...)
    law = "A == 7.85e-5 * (0.04 - 8e-6 * (p - 156300))"
    area_m2(pressure_Pa) = 7.85e-5 * (0.04 - 8e-6 * (pressure_Pa - 156300))
    limits = (; restriction_type="variable", max_area=3.14e-6, min_area=7.85e-13, area=7.85e-5, Cd=0.64, B_lam=0.999)
    gas = (; humidity_spec="relative_humidity", humidity_init=0.0, trace_gas_spec="mole_fraction",
        trace_gas_init=0.9997, T_init=293.15)
    parts = [
        component("properties", "moist_air_properties_ma", ["tank"]; trace_gas_model="track_fraction"),
        component("tank", "constant_volume_chamber_ma", ["tank", "wall"]; volume=0.12, area_A=7.85e-5, p_init=7e7, gas...),
        component("pipe", "pipe_ma", ["low", "end", "pipe wall"]; length=1.0, area=7.85e-5, Dh=0.01, p_init=101325.0, gas...),
        component("cap", "cap_ma", ["end"]),
        component("insulator 1", "perfect_insulator", ["wall"]),
        component("insulator 2", "perfect_insulator", ["pipe wall"]),
    ]
    sensor = component("sensor", "pressure_temperature_sensor_ma", ["low"]; reference="absolute", output_nodes=["p"])
    regulator = component("regulator", "equation_component", ["p", "A"]; ports=["p: signal_in", "A: signal_out"], equations=[law])
    valve = component("valve", "local_restriction_ma", ["tank", "low"]; limits..., input_nodes=["A"])
    network(components) = NuriNetwork.physical_network_from_params(Dict{String, Any}("name" => "net",
        "type" => "physical_network", "component" => components))
    regulated = network([sensor; parts; regulator; valve])
    y = zeros(NuriSystem.n_outputs(regulated))
    NuriSystem.outputs!(y, regulated, regulated.initial, Float64[], 0.0)
    pressure_Pa = y[1]    # 첫 부품이 압력 센서다.
    @test 160500 < pressure_Pa < 161300

    # 그 면적을 상수 신호로 받는 회로망도 밸브 뒤 압력이 같다.
    constant = component("area", "equation_component", ["A"]; ports=["A: signal_out"], equations=["A == $(area_m2(pressure_Pa))"])
    given = network([sensor; parts; constant; valve])
    check = zeros(NuriSystem.n_outputs(given))
    NuriSystem.outputs!(check, given, given.initial, Float64[], 0.0)
    @test check[1] ≈ pressure_Pa rtol = 1e-6
end
