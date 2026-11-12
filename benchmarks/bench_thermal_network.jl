# 출처: 작업 006의 선형 열수지 해석해와 작업 002의 유한체적 이산식이다.
# 단계 수와 허용 오차는 명세의 값을 그대로 사용한다.

using NuriSystem
import NuriHeat

function build_thermal_rc_network()
    network = ThermalNetwork()
    add_component!(network, "wall", ThermalResistor(0.5), "tank", "ambient")
    add_component!(network, "mass", ThermalCapacitor(1.0, 400.0), "tank")
    add_component!(network, "outside", FixedTemperature(300.0), "ambient")
    add_temperature_output!(network, "tank")
    return network
end

function build_two_capacity_network()
    network = ThermalNetwork()
    add_component!(network, "hot_mass", ThermalCapacitor(2.0, 400.0), "hot")
    add_component!(network, "cold_mass", ThermalCapacitor(1.0, 300.0), "cold")
    add_component!(network, "r_hot", ThermalResistor(0.25), "hot", "mid")
    add_component!(network, "r_cold", ThermalResistor(0.25), "mid", "cold")
    add_temperature_output!(network, "hot")
    add_temperature_output!(network, "cold")
    add_temperature_output!(network, "mid")
    add_heat_flow_output!(network, "r_hot")
    add_heat_flow_output!(network, "r_cold")
    return network
end

function build_resistor_chain(N)
    network = ThermalNetwork()
    L = 1.0
    k = 2.0
    area_m2 = 1.0
    source_W_m3 = 1000.0
    dx = L / N
    for i in 1:(N - 1)
        add_component!(network, "wall_$i", ThermalResistor(dx / (k * area_m2)),
            "cell_$i", "cell_$(i + 1)")
    end
    # 경계까지 거리가 반 셀이므로 경계 저항도 내부 저항의 절반이다.
    add_component!(network, "left_wall", ThermalResistor(dx / (2 * k * area_m2)), "cell_1", "left")
    add_component!(network, "right_wall", ThermalResistor(dx / (2 * k * area_m2)), "cell_$N", "right")
    add_component!(network, "left_source", FixedTemperature(300.0), "left")
    add_component!(network, "right_source", FixedTemperature(400.0), "right")
    for i in 1:N
        add_component!(network, "source_$i", HeatSource(source_W_m3 * dx * area_m2), "cell_$i")
        add_temperature_output!(network, "cell_$i")
    end
    return network
end

function build_thermal_single_block_system(network)
    system = BlockSystem()
    add_block!(system, "room", ThermalNetworkBlock(network))
    return system
end

function build_thermostat_system()
    network = ThermalNetwork()
    add_component!(network, "mass", ThermalCapacitor(1.0, 300.0), "room")
    add_component!(network, "wall", ThermalResistor(0.5), "room", "ambient")
    add_component!(network, "outside", FixedTemperature(300.0), "ambient")
    add_component!(network, "heater", ControlledHeatSource(), "room")
    add_temperature_output!(network, "room")
    system = build_thermal_single_block_system(network)
    add_block!(system, "setpoint", Constant(350.0))
    add_block!(system, "error", Sum([1, -1]))
    add_block!(system, "controller", Gain(8.0))
    connect!(system, ("setpoint", 1), ("error", 1))
    connect!(system, ("room", 1), ("error", 2))
    connect!(system, ("error", 1), ("controller", 1))
    connect!(system, ("controller", 1), ("room", 1))
    return system
end

function check_thermal_rc_convergence(method, lower_order, upper_order)
    # T(t) = 300 + 100 exp(-2t), R C = 0.5 s의 최종 오차로 시간 차수를 구한다.
    steps = [20, 40, 80, 160]
    errors_K = Float64[]
    for n in steps
        system = build_thermal_single_block_system(build_thermal_rc_network())
        result = simulate(system, method; t_end=1.0, n_steps=n)
        push!(errors_K, abs(signal(result, "room")[end] - (300 + 100 * exp(-2))))
    end
    orders = observed_order(1.0 ./ steps, errors_K)
    println("Thermal RC ", typeof(method), " steps: ", steps, " errors [K]: ", errors_K, " orders: ", orders)
    @test all(lower_order .<= orders .<= upper_order)
end

@testset "열회로망" begin
    check_thermal_rc_convergence(Euler(), 0.9, 1.1)
    check_thermal_rc_convergence(Heun(), 1.9, 2.1)
    check_thermal_rc_convergence(RK4(), 3.9, 4.1)

    # C_hot T_hot + C_cold T_cold = 1100 J이고 온도차는 100 exp(-3t) K다.
    steps = [40, 80, 160, 320]
    errors_K = Float64[]
    for n in steps
        system = build_thermal_single_block_system(build_two_capacity_network())
        result = simulate(system, RK4(); t_end=1.0, n_steps=n)
        hot_K = signal(result, "room", 1)
        cold_K = signal(result, "room", 2)
        mid_K = signal(result, "room", 3)
        exact_hot_K = 1100 / 3 + 100 * exp(-3) / 3
        push!(errors_K, abs(hot_K[end] - exact_hot_K))
        if n == 320
            energy_error_J = maximum(abs.(2 * hot_K + cold_K .- 1100))
            mid_error_K = maximum(abs.(mid_K - (hot_K + cold_K) / 2))
            flow_error_W = maximum(abs.(signal(result, "room", 4) - signal(result, "room", 5)))
            println("Thermal two-capacity balance errors [J, K, W]: ", [energy_error_J, mid_error_K, flow_error_W])
            @test energy_error_J < 1e-9
            @test mid_error_K < 1e-10
            @test flow_error_W < 1e-9
        end
    end
    orders = observed_order(1.0 ./ steps, errors_K)
    println("Thermal two-capacity RK4 steps: ", steps, " errors [K]: ", errors_K, " orders: ", orders)
    @test all(3.9 .<= orders .<= 4.1)

    # FVM의 면 열유량과 열저항의 절점 열수지는 같은 이산 방정식이다.
    # 기준은 작업 002 솔버이며 N=10,40에서 차이는 1e-9 K 미만이어야 한다.
    for N in [10, 40]
        block = ThermalNetworkBlock(build_resistor_chain(N))
        temperature_K = zeros(N)
        outputs!(temperature_K, block, Float64[], Float64[], 0.0)
        problem = NuriHeat.SteadyHeat1D(NuriHeat.UniformGrid1D(1.0, N),
            2.0, x -> 1000.0, 300.0, 400.0)
        difference_K = maximum(abs.(temperature_K - NuriHeat.solve(problem)))
        println("Thermal resistor chain cells: ", N, " FVM maximum difference [K]: ", difference_K)
        @test difference_K < 1e-9
    end

    # C dT/dt = 8(350-T) - 2(T-300)에서 T(t) = 340 - 40 exp(-10t)다.
    errors_K = Float64[]
    for n in steps
        result = simulate(build_thermostat_system(), RK4(); t_end=0.5, n_steps=n)
        push!(errors_K, abs(signal(result, "room")[end] - (340 - 40 * exp(-5))))
    end
    orders = observed_order(0.5 ./ steps, errors_K)
    println("Thermal thermostat RK4 steps: ", steps, " errors [K]: ", errors_K, " orders: ", orders)
    @test all(3.9 .<= orders .<= 4.1)
    @test errors_K[end] < 1e-8
end
