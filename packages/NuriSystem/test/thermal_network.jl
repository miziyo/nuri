# 해석 가능한 작은 회로로 절점 분류, 부호, 포트 순서와 오류 문맥을 검증한다.

function test_rc_network(; controlled_temperature=false)
    network = ThermalNetwork()
    add_component!(network, "wall", ThermalResistor(0.5), "tank", "ambient")
    add_component!(network, "mass", ThermalCapacitor(1.0, 400.0), "tank")
    if controlled_temperature
        add_component!(network, "outside", ControlledTemperature(), "ambient")
    else
        add_component!(network, "outside", FixedTemperature(300.0), "ambient")
    end
    add_temperature_output!(network, "tank")
    add_heat_flow_output!(network, "wall")
    return network
end

function test_thermal_system(network)
    system = BlockSystem()
    add_block!(system, "room", ThermalNetworkBlock(network))
    return system
end

function test_thermostat_network(; heat_flow_output=false)
    network = ThermalNetwork()
    add_component!(network, "mass", ThermalCapacitor(1.0, 300.0), "room")
    add_component!(network, "wall", ThermalResistor(0.5), "room", "ambient")
    add_component!(network, "outside", FixedTemperature(300.0), "ambient")
    add_component!(network, "heater", ControlledHeatSource(), "room")
    if heat_flow_output
        add_heat_flow_output!(network, "wall")
    else
        add_temperature_output!(network, "room")
    end
    return network
end

function test_thermostat_system(; heat_flow_output=false)
    system = test_thermal_system(test_thermostat_network(; heat_flow_output))
    add_block!(system, "setpoint", Constant(350.0))
    add_block!(system, "error", Sum([1, -1]))
    add_block!(system, "controller", Gain(8.0))
    connect!(system, ("setpoint", 1), ("error", 1))
    connect!(system, ("room", 1), ("error", 2))
    connect!(system, ("error", 1), ("controller", 1))
    connect!(system, ("controller", 1), ("room", 1))
    return system
end

function test_two_capacity_network()
    network = ThermalNetwork()
    # 절점 최초 등장 순서와 열용량 추가 순서를 다르게 해 상태 순서를 검증한다.
    add_component!(network, "r_cold", ThermalResistor(0.25), "mid", "cold")
    add_component!(network, "r_hot", ThermalResistor(0.25), "hot", "mid")
    add_component!(network, "hot_mass", ThermalCapacitor(2.0, 400.0), "hot")
    add_component!(network, "cold_mass", ThermalCapacitor(1.0, 300.0), "cold")
    add_temperature_output!(network, "hot")
    add_temperature_output!(network, "cold")
    add_temperature_output!(network, "mid")
    add_heat_flow_output!(network, "r_hot")
    add_heat_flow_output!(network, "r_cold")
    return network
end

function check_thermal_case_error(case, components, expected_component, expected_key)
    params = deepcopy(case.params)
    params["block"][1]["component"] = components
    message = argument_error_message(run_case, Case("invalid_thermal", "system", params))
    @test occursin("room", message)
    @test occursin(expected_component, message)
    @test occursin(expected_key, message)
end

@testset "열 부품의 유효 범위" begin
    for value in [0.0, -1.0, Inf, -Inf, NaN]
        @test_throws ArgumentError ThermalResistor(value)
        @test_throws ArgumentError ThermalCapacitor(value, 300.0)
    end
    for value in [Inf, -Inf, NaN]
        @test_throws ArgumentError ThermalCapacitor(1.0, value)
        @test_throws ArgumentError HeatSource(value)
        @test_throws ArgumentError FixedTemperature(value)
    end
    @test ThermalResistor(2).resistance_K_W == 2.0
    @test ThermalCapacitor(2, 300).initial_temperature_K == 300.0
    @test HeatSource(-10).heat_flow_W == -10.0
    @test FixedTemperature(0).temperature_K == 0.0
    @test ControlledHeatSource() isa ThermalComponent
    @test ControlledTemperature() isa ThermalComponent
end

@testset "열회로망 연결 오류와 반환값" begin
    network = ThermalNetwork()
    @test add_component!(network, "wall", ThermalResistor(1.0), "hot", "cold") === network
    @test add_temperature_output!(network, "hot") === network
    @test add_heat_flow_output!(network, "wall") === network
    message = argument_error_message(add_component!, network, "wall", HeatSource(0), "new")
    @test occursin("wall", message)
    message = argument_error_message(add_component!, network, "same_wall", ThermalResistor(1), "same", "same")
    @test occursin("same_wall", message)
    @test occursin("same", message)
    message = argument_error_message(add_temperature_output!, network, "absent")
    @test occursin("absent", message)
    message = argument_error_message(add_heat_flow_output!, network, "absent_wall")
    @test occursin("absent_wall", message)
    add_component!(network, "mass", ThermalCapacitor(1, 300), "hot")
    message = argument_error_message(add_heat_flow_output!, network, "mass")
    @test occursin("mass", message)
    message = argument_error_message(add_component!, network, "mass_2", ThermalCapacitor(1, 300), "hot")
    @test occursin("hot", message)
    @test_throws ArgumentError add_component!(network, "short_wall", ThermalResistor(1), "hot")
    @test_throws ArgumentError add_component!(network, "long_source", HeatSource(1), "hot", "cold")

    for first_source in [FixedTemperature(300), ControlledTemperature()]
        for second_source in [FixedTemperature(350), ControlledTemperature()]
            source_network = ThermalNetwork()
            add_component!(source_network, "first", first_source, "boundary")
            message = argument_error_message(add_component!, source_network, "second", second_source, "boundary")
            @test occursin("boundary", message)
        end
        source_network = ThermalNetwork()
        add_component!(source_network, "first", first_source, "boundary")
        message = argument_error_message(add_component!, source_network, "mass", ThermalCapacitor(1, 300), "boundary")
        @test occursin("boundary", message)
        capacity_network = ThermalNetwork()
        add_component!(capacity_network, "mass", ThermalCapacitor(1, 300), "boundary")
        message = argument_error_message(add_component!, capacity_network, "second", first_source, "boundary")
        @test occursin("boundary", message)
    end
end

@testset "빈 회로와 떠 있는 대수 절점" begin
    @test_throws ArgumentError ThermalNetworkBlock(ThermalNetwork())
    network = ThermalNetwork()
    add_component!(network, "source", HeatSource(1), "isolated")
    message = argument_error_message(ThermalNetworkBlock, network)
    @test occursin("isolated", message)
    network = ThermalNetwork()
    add_component!(network, "floating_wall", ThermalResistor(1), "floating_a", "floating_b")
    add_component!(network, "unrelated_mass", ThermalCapacitor(1, 300), "anchored")
    message = argument_error_message(ThermalNetworkBlock, network)
    @test occursin("floating_a", message)
    add_component!(network, "bridge", ThermalResistor(1), "floating_b", "anchored")
    @test ThermalNetworkBlock(network) isa Block
end

@testset "절점 분류와 대수 열수지" begin
    block = ThermalNetworkBlock(test_two_capacity_network())
    # 첫 등장 절점 순서와 부품 추가 순서를 각각 보존해야 한다.
    @test block.network.nodes == ["mid", "cold", "hot"]
    @test block.state_nodes == [3, 2]
    @test block.algebraic_nodes == [1]
    @test isempty(block.fixed_nodes)
    @test block.capacity_J_K == [2.0, 1.0]
    @test block.conductance_ss_W_K == [4.0 0.0; 0.0 4.0]
    @test block.conductance_sa_W_K == reshape([-4.0, -4.0], 2, 1)
    @test block.conductance_sf_W_K == zeros(2, 0)
    @test block.conductance_aa_W_K == reshape([8.0], 1, 1)
    @test block.conductance_as_W_K == [-4.0 -4.0]
    @test block.conductance_af_W_K == zeros(1, 0)
    @test n_states(block) == 2
    @test n_inputs(block) == 0
    @test n_outputs(block) == 5
    @test initial_state(block) == [400.0, 300.0]
    y = zeros(5)
    outputs!(y, block, initial_state(block), Float64[], 0.0)
    @test y == [400.0, 300.0, 350.0, 200.0, 200.0]
    dx = zeros(2)
    derivatives!(dx, block, initial_state(block), Float64[], 0.0)
    @test dx == [-100.0, 200.0]

    network = ThermalNetwork()
    add_component!(network, "hot", FixedTemperature(400), "hot")
    add_component!(network, "first", ThermalResistor(1), "hot", "mid")
    add_component!(network, "second", ThermalResistor(3), "mid", "cold")
    add_component!(network, "cold", FixedTemperature(300), "cold")
    add_temperature_output!(network, "mid")
    add_heat_flow_output!(network, "first")
    add_heat_flow_output!(network, "second")
    block = ThermalNetworkBlock(network)
    @test n_states(block) == 0
    @test n_inputs(block) == 0
    y = zeros(3)
    outputs!(y, block, Float64[], Float64[], 0.0)
    @test maximum(abs.(y - [375.0, 25.0, 25.0])) < 1e-12

    # 같은 두 절점을 반대로 연결한 저항은 열유량의 부호가 반대여야 한다.
    reverse_network = deepcopy(network)
    add_component!(reverse_network, "reverse", ThermalResistor(1), "mid", "hot")
    add_heat_flow_output!(reverse_network, "reverse")
    reverse_block = ThermalNetworkBlock(reverse_network)
    reverse_output = zeros(4)
    outputs!(reverse_output, reverse_block, Float64[], Float64[], 0.0)
    @test reverse_output[2] == -reverse_output[4]
end

@testset "입출력 등록 순서와 열원 합산" begin
    network = ThermalNetwork()
    add_component!(network, "heater", ControlledHeatSource(), "state")
    add_component!(network, "mass", ThermalCapacitor(2, 400), "state")
    add_component!(network, "ambient", ControlledTemperature(), "fixed")
    add_component!(network, "source", HeatSource(7), "state")
    add_component!(network, "sink", HeatSource(-2), "state")
    add_component!(network, "mid_source", ControlledHeatSource(), "mid")
    add_component!(network, "first", ThermalResistor(1), "state", "mid")
    add_component!(network, "second", ThermalResistor(1), "mid", "fixed")
    add_heat_flow_output!(network, "first")
    add_temperature_output!(network, "mid")
    add_temperature_output!(network, "state")
    add_temperature_output!(network, "fixed")
    block = ThermalNetworkBlock(network)
    @test n_inputs(block) == 3
    @test block.input_nodes == [1, 2, 3]
    @test block.input_is_temperature == [false, true, false]
    @test block.state_nodes == [1]
    @test block.fixed_nodes == [2]
    @test block.algebraic_nodes == [3]
    @test block.heat_source_W == [5.0, 0.0, 0.0]
    @test block.conductance_ss_W_K == reshape([1.0], 1, 1)
    @test block.conductance_sa_W_K == reshape([-1.0], 1, 1)
    @test block.conductance_sf_W_K == reshape([0.0], 1, 1)
    @test block.conductance_aa_W_K == reshape([2.0], 1, 1)
    @test block.conductance_as_W_K == reshape([-1.0], 1, 1)
    @test block.conductance_af_W_K == reshape([-1.0], 1, 1)
    y = zeros(4)
    outputs!(y, block, [400.0], [10.0, 300.0, 20.0], 0.0)
    @test y == [40.0, 360.0, 400.0, 300.0]
    dx = zeros(1)
    derivatives!(dx, block, [400.0], [10.0, 300.0, 20.0], 0.0)
    @test dx == [-12.5]
end

@testset "열원 합산의 부동소수점 순서" begin
    network = ThermalNetwork()
    add_component!(network, "mass", ThermalCapacitor(1.0, 300.0), "state")
    add_component!(network, "large_source", HeatSource(1e16), "state")
    add_component!(network, "large_sink", HeatSource(-1e16), "state")
    add_component!(network, "small_source", HeatSource(1.0), "state")
    # (1e16 - 1e16) + 1과 1e16 + (-1e16 + 1)은 같은 부동소수점 값이 아니다.
    @test ThermalNetworkBlock(network).heat_source_W == [1.0]
end

@testset "직접 전달과 피드백 루프" begin
    @test !has_direct_feedthrough(ThermalNetworkBlock(test_rc_network()))
    state_network = test_thermostat_network()
    state_block = ThermalNetworkBlock(state_network)
    @test !has_direct_feedthrough(state_block)
    # 피드백 입력이 아직 계산되지 않아도 상태 온도는 출력할 수 있어야 한다.
    y = zeros(1)
    outputs!(y, state_block, [310.0], Float64[], 0.0)
    @test y == [310.0]
    result = simulate(test_thermostat_system(), RK4(); t_end=0.5, n_steps=100)
    @test abs(signal(result, "room")[end] - (340 - 40 * exp(-5))) < 1e-7
    flow_network = test_thermostat_network(; heat_flow_output=true)
    @test has_direct_feedthrough(ThermalNetworkBlock(flow_network))
    add_component!(state_network, "extra_wall", ThermalResistor(1), "room", "mid")
    add_temperature_output!(state_network, "mid")
    @test has_direct_feedthrough(ThermalNetworkBlock(state_network))
    fixed_output_network = test_thermostat_network()
    add_temperature_output!(fixed_output_network, "ambient")
    @test has_direct_feedthrough(ThermalNetworkBlock(fixed_output_network))
    # 작업 009부터 대수 루프를 푼다. 벽 열유량 Q_wall = 2(T - 300)을 되먹임하면
    # dT/dt = 8(350 - Q_wall) - Q_wall = 2800 - 18(T - 300)이다.
    system = test_thermostat_system(; heat_flow_output=true)
    result = simulate(system, RK4(); t_end=0.5, n_steps=100)
    exact_wall_flow_W = (2800 / 9) * (1 - exp(-18 * 0.5))
    @test abs(signal(result, "room")[end] - exact_wall_flow_W) < 1e-6
end

@testset "제어 온도원과 블록 독립성" begin
    fixed_result = simulate(test_thermal_system(test_rc_network()), RK4(); t_end=1.0, n_steps=100)
    controlled_system = test_thermal_system(test_rc_network(; controlled_temperature=true))
    add_block!(controlled_system, "ambient", Constant(300))
    connect!(controlled_system, ("ambient", 1), ("room", 1))
    controlled_result = simulate(controlled_system, RK4(); t_end=1.0, n_steps=100)
    @test maximum(abs.(signal(fixed_result, "room") - signal(controlled_result, "room"))) < 1e-12
    @test maximum(abs.(signal(fixed_result, "room", 2) - signal(controlled_result, "room", 2))) < 1e-12
    network = test_rc_network()
    block = ThermalNetworkBlock(network)
    system = BlockSystem()
    add_block!(system, "room", block)
    before = simulate(system, RK4(); t_end=1.0, n_steps=100)
    add_component!(network, "extra_mass", ThermalCapacitor(1, 500), "extra")
    add_component!(network, "extra_heat", HeatSource(100), "tank")
    add_temperature_output!(network, "extra")
    @test n_states(block) == 1
    @test n_outputs(block) == 2
    after = simulate(system, RK4(); t_end=1.0, n_steps=100)
    @test before.t == after.t
    @test before.outputs == after.outputs
    @test before.names == after.names
    initial = initial_state(block)
    initial[1] = 0
    @test initial_state(block) == [400.0]
end

@testset "열회로망 케이스와 CLI" begin
    root = normpath(joinpath(@__DIR__, "../../.."))
    rc_path = joinpath(root, "examples/system/thermal_rc.toml")
    thermostat_path = joinpath(root, "examples/system/thermostat.toml")
    rc_case = load_case(rc_path)
    rc_result = run_case(rc_case)
    rc_api_result = simulate(test_thermal_system(test_rc_network()), RK4(); t_end=1.0, n_steps=100)
    @test rc_result.outputs == rc_api_result.outputs
    @test rc_result.t == rc_api_result.t
    thermostat_result = run_case(load_case(thermostat_path))
    thermostat_api_result = simulate(test_thermostat_system(), RK4(); t_end=0.5, n_steps=100)
    @test thermostat_result.outputs == thermostat_api_result.outputs
    @test thermostat_result.t == thermostat_api_result.t

    # 출력 목록 두 개가 모두 생략되어도 상태 적분을 실행할 수 있어야 한다.
    params = deepcopy(rc_case.params)
    delete!(params["block"][1], "temperature_outputs")
    delete!(params["block"][1], "heat_flow_outputs")
    @test size(run_case(Case("no_outputs", "system", params)).outputs["room"], 1) == 0

    component_cases = [
        Dict{String, Any}("name" => "wall", "type" => "resistor", "nodes" => ["tank", "ambient"], "R" => 0.5),
        Dict{String, Any}("name" => "mass", "type" => "capacitor", "nodes" => ["tank"], "C" => 1.0, "T0" => 400.0),
        Dict{String, Any}("name" => "heater", "type" => "heat_source", "nodes" => ["tank"], "Q" => 1.0),
        Dict{String, Any}("name" => "outside", "type" => "fixed_temperature", "nodes" => ["ambient"], "T" => 300.0),
        Dict{String, Any}("name" => "heater", "type" => "controlled_heat_source", "nodes" => ["tank"]),
        Dict{String, Any}("name" => "outside", "type" => "controlled_temperature", "nodes" => ["ambient"])
    ]
    for component in component_cases
        for key in keys(component)
            incomplete = deepcopy(component)
            delete!(incomplete, key)
            expected_name = key == "name" ? "?" : component["name"]
            check_thermal_case_error(rc_case, [incomplete], expected_name, key)
        end
        wrong_nodes = deepcopy(component)
        wrong_nodes["nodes"] = String[]
        check_thermal_case_error(rc_case, [wrong_nodes], component["name"], "nodes")
        wrong_nodes["nodes"] = ["first", "second", "third"]
        check_thermal_case_error(rc_case, [wrong_nodes], component["name"], "nodes")
    end
    unknown = Dict{String, Any}("name" => "unknown_part", "type" => "unknown", "nodes" => ["tank"])
    check_thermal_case_error(rc_case, [unknown], "unknown_part", "unknown")
    params = deepcopy(rc_case.params)
    delete!(params["block"][1], "component")
    message = argument_error_message(run_case, Case("missing_components", "system", params))
    @test occursin("room", message)
    @test occursin("component", message)

    # 제어 온도원과 일정 열원의 TOML 경로도 API와 같은 수치식을 사용한다.
    params = deepcopy(rc_case.params)
    params["block"][1]["component"][3] = component_cases[6]
    push!(params["block"][1]["component"], component_cases[3])
    push!(params["block"], Dict("name" => "ambient", "type" => "constant", "value" => 300.0))
    params["connection"] = [Dict("from" => "ambient:1", "to" => "room:1")]
    controlled_network = test_rc_network(; controlled_temperature=true)
    add_component!(controlled_network, "heater", HeatSource(1), "tank")
    controlled_system = test_thermal_system(controlled_network)
    add_block!(controlled_system, "ambient", Constant(300))
    connect!(controlled_system, ("ambient", 1), ("room", 1))
    api_result = simulate(controlled_system, RK4(); t_end=1.0, n_steps=100)
    @test run_case(Case("controlled", "system", params)).outputs == api_result.outputs

    cli = joinpath(root, "bin/nuri.jl")
    output = IOBuffer()
    process = run(pipeline(ignorestatus(`$(Base.julia_cmd()) --startup-file=no --project=$root $cli run $thermostat_path`),
        stdout=output, stderr=output))
    @test process.exitcode == 0
    @test occursin("room:1 = ", String(take!(output)))
end

# 검수 추가: 조립 메서드가 없는 새 부품 타입은 조용히 무시되지 않고 오류가 된다.
struct ComponentWithoutAssembly <: NuriSystem.ThermalComponent end

@testset "조립 메서드가 없는 부품의 오류" begin
    network = ThermalNetwork()
    add_component!(network, "unknown", ComponentWithoutAssembly(), "node")
    @test_throws ArgumentError ThermalNetworkBlock(network)
end
