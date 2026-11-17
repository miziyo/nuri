# 복사 열유량의 방향, 정확한 미분, 기준점과 API·케이스 일치를 검증한다.

function test_radiation_shield_system()
    network = ThermalNetwork()
    add_component!(network, "hot", FixedTemperature(600.0), "hot")
    add_component!(network, "cold", FixedTemperature(300.0), "cold")
    nodes = ["hot", "shield_1", "shield_2", "shield_3", "cold"]
    for i in 1:4
        add_component!(network, "gap_$i", ThermalRadiation(1.0, 1.0), nodes[i], nodes[i + 1])
    end
    for i in 1:3
        add_temperature_output!(network, "shield_$i")
    end
    for i in 1:4
        add_heat_flow_output!(network, "gap_$i")
    end
    system = BlockSystem()
    add_block!(system, "shield", ThermalNetworkBlock(network))
    return system
end

function test_radiation_dynamic_block(; reverse=false)
    network = ThermalNetwork()
    add_component!(network, "body", ThermalCapacitor(1000.0, 1000.0), "body")
    add_component!(network, "wall", ThermalResistor(0.01), "body", "surface")
    if reverse
        add_component!(network, "gap", ThermalRadiation(1.0, 1.0), "space", "surface")
    else
        add_component!(network, "gap", ThermalRadiation(1.0, 1.0), "surface", "space")
    end
    add_component!(network, "space", ControlledTemperature(), "space")
    add_component!(network, "heater", ControlledHeatSource(), "surface")
    add_temperature_output!(network, "body")
    add_temperature_output!(network, "surface")
    add_heat_flow_output!(network, "gap")
    return ThermalNetworkBlock(network)
end

@testset "복사 부품과 열유량 인터페이스" begin
    for value in [0.0, -1.0, Inf, -Inf, NaN]
        @test_throws ArgumentError ThermalRadiation(value, 0.8)
        @test_throws ArgumentError ThermalRadiation(1.0, value)
    end
    @test_throws ArgumentError ThermalRadiation(1.0, 1.01)
    @test ThermalRadiation(2, 1).area_m2 == 2.0
    @test ThermalRadiation(2, 1).emissivity == 1.0
    component = ThermalRadiation(0.5, 0.9)
    coefficient_W_K4 = 0.9 * 5.670374419e-8 * 0.5
    @test heat_flow(component, 700.0, 400.0) == coefficient_W_K4 * (700.0^4 - 400.0^4)
    @test heat_flow(component, 400.0, 700.0) == -heat_flow(component, 700.0, 400.0)
    @test heat_flow(component, 400.0, 400.0) == 0.0
    derivatives_W_K = heat_flow_derivatives(component, 700.0, 400.0)
    @test derivatives_W_K[1] == 4 * 0.9 * 5.670374419e-8 * 0.5 * 700.0^3
    @test derivatives_W_K[2] == -4 * 0.9 * 5.670374419e-8 * 0.5 * 400.0^3
    for component in [ThermalResistor(0.02), ThermalRadiation(0.5, 0.9)]
        step_K = 1e-3
        first_difference_W_K = (heat_flow(component, 700.0 + step_K, 400.0) -
            heat_flow(component, 700.0 - step_K, 400.0)) / (2 * step_K)
        second_difference_W_K = (heat_flow(component, 700.0, 400.0 + step_K) -
            heat_flow(component, 700.0, 400.0 - step_K)) / (2 * step_K)
        first_derivative_W_K, second_derivative_W_K = heat_flow_derivatives(component, 700.0, 400.0)
        @test abs(first_derivative_W_K / first_difference_W_K - 1) < 1e-6
        @test abs(second_derivative_W_K / second_difference_W_K - 1) < 1e-6
    end
    resistor = ThermalResistor(0.02)
    @test heat_flow(resistor, 700.0, 400.0) == (700.0 - 400.0) / 0.02
    @test heat_flow_derivatives(resistor, 700.0, 400.0) == (50.0, -50.0)
end

@testset "복사 연결과 기준점 검사" begin
    network = ThermalNetwork()
    message = argument_error_message(add_component!, network, "gap", ThermalRadiation(1, 1), "same", "same")
    @test endswith(message, "radiation gap has identical nodes same")
    @test isempty(network.nodes)
    @test isempty(network.connections)
    @test_throws ArgumentError add_component!(network, "short_gap", ThermalRadiation(1, 1), "a")
    add_component!(network, "gap", ThermalRadiation(1, 1), "plate", "space")
    add_component!(network, "space", FixedTemperature(3.0), "space")
    add_component!(network, "heater", HeatSource(1000.0), "plate")
    @test add_heat_flow_output!(network, "gap") === network
    block = ThermalNetworkBlock(network)
    @test block.nonlinear_solver == NewtonSolver()
    @test block.conductance_aa_W_K == zeros(1, 1)
    @test length(block.nonlinear_components) == 1
    y = zeros(1)
    outputs!(y, block, Float64[], Float64[], 0.0)
    @test abs(y[1] - 1000.0) < 1e-8

    floating = ThermalNetwork()
    add_component!(floating, "gap", ThermalRadiation(1, 1), "first", "second")
    message = argument_error_message(ThermalNetworkBlock, floating)
    @test occursin("floating algebraic node first", message)
    add_component!(floating, "mass", ThermalCapacitor(1.0, 300.0), "unrelated")
    @test_throws ArgumentError ThermalNetworkBlock(floating)
    message = argument_error_message(add_heat_flow_output!, floating, "mass")
    @test endswith(message, "heat flow output mass is not a two-node component")

    for known_temperature_K in [0.0, -1.0]
        invalid = ThermalNetwork()
        add_component!(invalid, "heater", HeatSource(1000.0), "plate")
        add_component!(invalid, "space", FixedTemperature(known_temperature_K), "space")
        add_component!(invalid, "gap", ThermalRadiation(1, 1), "plate", "space")
        add_temperature_output!(invalid, "plate")
        message = argument_error_message(outputs!, zeros(1), ThermalNetworkBlock(invalid),
            Float64[], Float64[], 0.0)
        @test endswith(message, "nonlinear thermal network needs a positive mean known temperature")
    end
end

@testset "비선형 잔차와 야코비안의 부호" begin
    system = test_radiation_shield_system()
    block = system.blocks[1]
    known_temperature_K = copy(block.fixed_temperature_K)
    trial_temperature_K = [550.0, 500.0, 450.0]
    right_hand_side_W = zeros(3)
    residual_W = NuriSystem.thermal_algebraic_residual(block, known_temperature_K,
        right_hand_side_W, trial_temperature_K)
    coefficient_W_K4 = 5.670374419e-8
    @test residual_W ≈ coefficient_W_K4 .* [2 * 550.0^4 - 600.0^4 - 500.0^4,
        2 * 500.0^4 - 550.0^4 - 450.0^4, 2 * 450.0^4 - 500.0^4 - 300.0^4]
    jacobian_W_K = NuriSystem.thermal_algebraic_jacobian(block, known_temperature_K, trial_temperature_K)
    difference_W_K = zeros(3, 3)
    step_K = 1e-3
    for column in 1:3
        plus_temperature_K = copy(trial_temperature_K)
        minus_temperature_K = copy(trial_temperature_K)
        plus_temperature_K[column] += step_K
        minus_temperature_K[column] -= step_K
        plus_residual_W = NuriSystem.thermal_algebraic_residual(block, known_temperature_K,
            right_hand_side_W, plus_temperature_K)
        minus_residual_W = NuriSystem.thermal_algebraic_residual(block, known_temperature_K,
            right_hand_side_W, minus_temperature_K)
        difference_W_K[:, column] = (plus_residual_W - minus_residual_W) / (2 * step_K)
    end
    @test maximum(abs.(jacobian_W_K - difference_W_K)) / maximum(abs, difference_W_K) < 1e-6
end

@testset "복사 상태 열수지와 호출 독립성" begin
    network = ThermalNetwork()
    add_component!(network, "first", ThermalCapacitor(2.0, 700.0), "first")
    add_component!(network, "second", ThermalCapacitor(3.0, 400.0), "second")
    add_component!(network, "gap", ThermalRadiation(0.5, 0.9), "first", "second")
    block = ThermalNetworkBlock(network)
    dx = zeros(2)
    derivatives!(dx, block, [700.0, 400.0], Float64[], 0.0)
    component_flow_W = heat_flow(ThermalRadiation(0.5, 0.9), 700.0, 400.0)
    @test dx == [-component_flow_W / 2, component_flow_W / 3]
    @test abs(2 * dx[1] + 3 * dx[2]) < 1e-10

    block = test_radiation_dynamic_block()
    @test has_direct_feedthrough(block)
    first_output_K_W = zeros(3)
    repeated_output_K_W = zeros(3)
    reversed_output_K_W = zeros(3)
    outputs!(first_output_K_W, block, [1000.0], [0.0, 25.0], 0.0)
    outputs!(repeated_output_K_W, block, [600.0], [300.0, -20.0], 0.0)
    outputs!(repeated_output_K_W, block, [1000.0], [0.0, 25.0], 0.0)
    @test first_output_K_W == repeated_output_K_W
    outputs!(reversed_output_K_W, test_radiation_dynamic_block(; reverse=true),
        [1000.0], [0.0, 25.0], 0.0)
    @test first_output_K_W[1:2] == reversed_output_K_W[1:2]
    @test first_output_K_W[3] == -reversed_output_K_W[3]
    surface_K = first_output_K_W[2]
    @test abs((surface_K - 1000.0) / 0.01 + first_output_K_W[3] - 25.0) < 1e-8
    dx = zeros(1)
    derivatives!(dx, block, [1000.0], [0.0, 25.0], 0.0)
    @test dx[1] == (-(1000.0 - surface_K) / 0.01) / 1000.0
    message = argument_error_message(outputs!, zeros(3), block, [300.0], [-500.0, 0.0], 0.0)
    @test occursin("positive mean known temperature", message)
    system = BlockSystem()
    add_block!(system, "body", block)
    add_block!(system, "space", Constant(0.0))
    add_block!(system, "heater", Constant(25.0))
    connect!(system, ("space", 1), ("body", 1))
    connect!(system, ("heater", 1), ("body", 2))
    first_result = simulate(system, RK4(); t_end=1.0, n_steps=10)
    @test simulate(system, RK4(); t_end=1.0, n_steps=10) == first_result
end

@testset "복사 케이스 파일과 API 일치" begin
    root = normpath(joinpath(@__DIR__, "..", "..", ".."))
    case = load_case(joinpath(root, "examples", "system", "radiation_shield.toml"))
    api_result = simulate(test_radiation_shield_system(), RK4(); t_end=1.0, n_steps=1)
    @test run_case(case) == api_result
    @test run_case(case) == run_case(case)
    for key in ["name", "type", "nodes", "A", "emissivity"]
        params = deepcopy(case.params)
        component = params["block"][1]["component"][3]
        delete!(component, key)
        message = argument_error_message(run_case, Case("invalid_radiation", "system", params))
        @test occursin("shield", message)
        @test occursin(key == "name" ? "?" : "gap_1", message)
        @test occursin("missing key $key", message)
    end
end

@testset "비선형 부품 없는 회로의 비트 동일성" begin
    network = ThermalNetwork()
    add_component!(network, "hot", FixedTemperature(637.25), "hot")
    add_component!(network, "cold", FixedTemperature(293.15), "cold")
    add_component!(network, "first", ThermalResistor(0.31), "hot", "first")
    add_component!(network, "middle", ThermalResistor(0.73), "first", "second")
    add_component!(network, "last", ThermalResistor(0.19), "second", "cold")
    add_component!(network, "heater", HeatSource(17.3), "second")
    add_temperature_output!(network, "first")
    add_temperature_output!(network, "second")
    add_heat_flow_output!(network, "middle")
    block = ThermalNetworkBlock(network)
    @test isempty(block.nonlinear_components)
    # 기존 경로의 우변 연산 순서와 밀집 풀이를 그대로 기준으로 쓴다.
    right_hand_side_W = block.heat_source_W[block.algebraic_nodes]
    right_hand_side_W -= block.conductance_as_W_K * Float64[]
    right_hand_side_W -= block.conductance_af_W_K * block.fixed_temperature_K[block.fixed_nodes]
    exact_temperature_K = solve_dense(block.conductance_aa_W_K, right_hand_side_W)
    exact_flow_W = (exact_temperature_K[1] - exact_temperature_K[2]) / 0.73
    y = zeros(3)
    outputs!(y, block, Float64[], Float64[], 0.0)
    @test reinterpret(UInt64, y) == reinterpret(UInt64, [exact_temperature_K; exact_flow_W])
end
