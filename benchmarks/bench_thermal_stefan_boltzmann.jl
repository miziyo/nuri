# 출처: Stefan-Boltzmann 법칙과 변수 분리로 얻은 복사 냉각 해석해다.
# 작업 008의 물성, 단계 수, 기준값과 허용 오차를 그대로 사용한다.

using NuriSystem

# 출처: CODATA 2018 Stefan-Boltzmann 상수 [W/(m² K⁴)].
# 기준해는 패키지의 상수를 쓰지 않고 이 값으로 따로 계산한다.
const BENCH_STEFAN_BOLTZMANN_W_M2_K4 = 5.670374419e-8

function radiation_benchmark_system(network)
    system = BlockSystem()
    add_block!(system, "thermal", ThermalNetworkBlock(network))
    return system
end

function build_radiating_plate_network()
    network = ThermalNetwork()
    add_component!(network, "heater", HeatSource(1000.0), "plate")
    add_component!(network, "space", FixedTemperature(3.0), "space")
    add_component!(network, "gap", ThermalRadiation(1.0, 0.8), "plate", "space")
    add_temperature_output!(network, "plate")
    return network
end

function build_radiation_shield_network()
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
    return network
end

function build_conduction_radiation_network()
    # 제조해의 두 대수 온도를 먼저 정하고 직렬 열유량으로 경계 온도를 역산한다.
    component_flow_W = 0.9 * BENCH_STEFAN_BOLTZMANN_W_M2_K4 * 0.5 * (700.0^4 - 400.0^4)
    hot_temperature_K = 700.0 + 0.02 * component_flow_W
    cold_temperature_K = 400.0 - 0.05 * component_flow_W
    network = ThermalNetwork()
    add_component!(network, "hot", FixedTemperature(hot_temperature_K), "hot")
    add_component!(network, "hot_wall", ThermalResistor(0.02), "hot", "a")
    add_component!(network, "gap", ThermalRadiation(0.5, 0.9), "a", "b")
    add_component!(network, "cold_wall", ThermalResistor(0.05), "b", "cold")
    add_component!(network, "cold", FixedTemperature(cold_temperature_K), "cold")
    add_temperature_output!(network, "a")
    add_temperature_output!(network, "b")
    return network
end

function build_stefan_cooling_network()
    network = ThermalNetwork()
    add_component!(network, "body", ThermalCapacitor(1000.0, 1000.0), "body")
    add_component!(network, "room", FixedTemperature(300.0), "room")
    add_component!(network, "gap", ThermalRadiation(1.0, 1.0), "body", "room")
    add_temperature_output!(network, "body")
    return network
end

function stefan_cooling_primitive(temperature_K, ambient_temperature_K)
    # Φ'(T) = 1/(T⁴ - T_e⁴)이므로 적분 구간을 뒤집어 냉각 시간을 양수로 만든다.
    logarithm = log((temperature_K - ambient_temperature_K) / (temperature_K + ambient_temperature_K))
    angle = atan(temperature_K / ambient_temperature_K)
    return (logarithm - 2 * angle) / (4 * ambient_temperature_K^3)
end

function build_radiating_surface_network()
    # 표면의 순간 열수지 T_body = T_surface + R σ A T_surface⁴로 초기값을 정한다.
    initial_temperature_K = 800.0 + 0.01 * BENCH_STEFAN_BOLTZMANN_W_M2_K4 * 800.0^4
    network = ThermalNetwork()
    add_component!(network, "body", ThermalCapacitor(1000.0, initial_temperature_K), "body")
    add_component!(network, "wall", ThermalResistor(0.01), "body", "surface")
    add_component!(network, "gap", ThermalRadiation(1.0, 1.0), "surface", "space")
    add_component!(network, "space", FixedTemperature(0.0), "space")
    add_temperature_output!(network, "body")
    add_temperature_output!(network, "surface")
    return network
end

@testset "Stefan-Boltzmann 복사 열수지" begin
    # ε σ A (T⁴ - T_space⁴) = Q를 T에 대해 풀면 평형 온도를 얻는다.
    # 기준 허용 오차는 1e-9 K다. T_ref=3 K의 먼 초기값도 그대로 사용한다.
    exact_plate_K = (1000.0 / (0.8 * BENCH_STEFAN_BOLTZMANN_W_M2_K4) + 3.0^4)^(1 / 4)
    result = simulate(radiation_benchmark_system(build_radiating_plate_network()),
        RK4(); t_end=1.0, n_steps=1)
    numerical_plate_K = signal(result, "thermal")[end]
    plate_error_K = abs(numerical_plate_K - exact_plate_K)
    println("Radiation plate reference [K]: ", exact_plate_K, " numerical [K]: ", numerical_plate_K,
        " error [K]: ", plate_error_K)
    @test plate_error_K < 1e-9

    # 출처: Incropera 외, Fundamentals of Heat and Mass Transfer, 표면 사이 복사 교환 장.
    # 각 간격의 σ A (T_i⁴ - T_{i+1}⁴)가 같으므로 T⁴는 간격 번호에 대해 선형이다.
    # 온도 오차 1e-9 K, 열유량 오차 1e-8 W, 차폐 효과의 상대 오차 1e-14를 검사한다.
    N = 3
    unshielded_W = BENCH_STEFAN_BOLTZMANN_W_M2_K4 * (600.0^4 - 300.0^4)
    exact_flow_W = unshielded_W / (N + 1)
    exact_shield_K = [(600.0^4 - i * (600.0^4 - 300.0^4) / (N + 1))^(1 / 4) for i in 1:N]
    result = simulate(radiation_benchmark_system(build_radiation_shield_network()),
        RK4(); t_end=1.0, n_steps=1)
    numerical_shield_K = [signal(result, "thermal", i)[end] for i in 1:N]
    numerical_flows_W = [signal(result, "thermal", i)[end] for i in 4:7]
    shield_errors_K = abs.(numerical_shield_K - exact_shield_K)
    flow_errors_W = abs.(numerical_flows_W .- exact_flow_W)
    shielding_relative_error = maximum(abs.((N + 1) .* numerical_flows_W .- unshielded_W)) / abs(unshielded_W)
    println("Radiation shields reference [K]: ", exact_shield_K, " numerical [K]: ", numerical_shield_K,
        " errors [K]: ", shield_errors_K)
    println("Radiation gaps reference [W]: ", exact_flow_W, " numerical [W]: ", numerical_flows_W,
        " errors [W]: ", flow_errors_W, " shielding relative error: ", shielding_relative_error)
    @test all(shield_errors_K .< 1e-9)
    @test all(flow_errors_W .< 1e-8)
    @test shielding_relative_error < 1e-14

    # 제조해 T_a=700 K, T_b=400 K로 경계를 만들었으므로 기준 오차는 1e-9 K다.
    result = simulate(radiation_benchmark_system(build_conduction_radiation_network()),
        RK4(); t_end=1.0, n_steps=1)
    exact_mixed_K = [700.0, 400.0]
    numerical_mixed_K = [signal(result, "thermal", i)[end] for i in 1:2]
    mixed_errors_K = abs.(numerical_mixed_K - exact_mixed_K)
    println("Conduction radiation reference [K]: ", exact_mixed_K, " numerical [K]: ", numerical_mixed_K,
        " errors [K]: ", mixed_errors_K)
    @test all(mixed_errors_K .< 1e-9)

    # C dT/dt = -σ A (T⁴ - T_e⁴)를 변수 분리하여 t=(C/(σ A))(Φ(T0)-Φ(T))를 얻는다.
    # T=500 K에 도달하는 시각을 역산한다. 단계 수와 허용 오차는 작업 008의 값이다.
    cooling_end_s = (1000.0 / BENCH_STEFAN_BOLTZMANN_W_M2_K4) *
        (stefan_cooling_primitive(1000.0, 300.0) - stefan_cooling_primitive(500.0, 300.0))
    steps = [10, 20, 40, 80]
    cooling_values_K = Float64[]
    cooling_errors_K = Float64[]
    for n in steps
        result = simulate(radiation_benchmark_system(build_stefan_cooling_network()),
            RK4(); t_end=cooling_end_s, n_steps=n)
        temperature_K = signal(result, "thermal")[end]
        push!(cooling_values_K, temperature_K)
        push!(cooling_errors_K, abs(temperature_K - 500.0))
    end
    cooling_orders = observed_order(cooling_end_s ./ steps, cooling_errors_K)
    println("Stefan cooling time [s]: ", cooling_end_s, " steps: ", steps, " reference [K]: ", 500.0,
        " numerical [K]: ", cooling_values_K, " errors [K]: ", cooling_errors_K, " orders: ", cooling_orders)
    @test all(diff(cooling_errors_K) .< 0)
    @test all(cooling_orders .>= 3.9)
    @test cooling_errors_K[end] < 1e-6

    # 표면 열수지로 T_body=T_s+R c T_s⁴를 쓰고 C dT_body/dt=-c T_s⁴에 대입한다.
    # 적분하면 t=(C/c)[(T_s⁻³-T_s0⁻³)/3+4 R c ln(T_s0/T_s)]이다.
    # 물체와 표면 모두 차수 [3.9,4.1], 80단계 오차 1e-6 K 미만이어야 한다.
    surface_end_s = (1000.0 / BENCH_STEFAN_BOLTZMANN_W_M2_K4) *
        ((500.0^-3 - 800.0^-3) / 3 + 4 * 0.01 * BENCH_STEFAN_BOLTZMANN_W_M2_K4 * log(800.0 / 500.0))
    exact_body_K = 500.0 + 0.01 * BENCH_STEFAN_BOLTZMANN_W_M2_K4 * 500.0^4
    body_values_K = Float64[]
    surface_values_K = Float64[]
    body_errors_K = Float64[]
    surface_errors_K = Float64[]
    for n in steps
        result = simulate(radiation_benchmark_system(build_radiating_surface_network()),
            RK4(); t_end=surface_end_s, n_steps=n)
        body_K = signal(result, "thermal", 1)[end]
        surface_K = signal(result, "thermal", 2)[end]
        push!(body_values_K, body_K)
        push!(surface_values_K, surface_K)
        push!(body_errors_K, abs(body_K - exact_body_K))
        push!(surface_errors_K, abs(surface_K - 500.0))
    end
    body_orders = observed_order(surface_end_s ./ steps, body_errors_K)
    surface_orders = observed_order(surface_end_s ./ steps, surface_errors_K)
    println("Radiating body time [s]: ", surface_end_s, " steps: ", steps, " reference [K]: ", exact_body_K,
        " numerical [K]: ", body_values_K, " errors [K]: ", body_errors_K, " orders: ", body_orders)
    println("Radiating surface reference [K]: ", 500.0, " numerical [K]: ", surface_values_K,
        " errors [K]: ", surface_errors_K, " orders: ", surface_orders)
    @test all(3.9 .<= body_orders .<= 4.1)
    @test all(3.9 .<= surface_orders .<= 4.1)
    @test body_errors_K[end] < 1e-6
    @test surface_errors_K[end] < 1e-6
end
