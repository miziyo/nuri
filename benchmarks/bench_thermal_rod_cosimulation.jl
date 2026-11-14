# 출처: 작업 007의 동일 공간 이산화 선형 ODE와 θ 기법의 셀 열수지다.
# 기준 매개변수, 단계 수와 허용 오차는 명세의 값을 그대로 사용한다.

using NuriHeat
using NuriSystem
using LinearAlgebra

function build_rod_tank_cosimulation()
    grid = UniformGrid1D(1.0, 10)
    rod = HeatRodBlock(grid, 100.0, 1.0e5, 0.01, x -> 0.0,
        x -> 300.0, CrankNicolson(), 4)
    network = ThermalNetwork()
    add_component!(network, "mass", ThermalCapacitor(2000.0, 300.0), "tank")
    add_component!(network, "heater", ControlledHeatSource(), "tank")
    add_temperature_output!(network, "tank")
    system = BlockSystem()
    add_block!(system, "rod", rod)
    add_block!(system, "left", Constant(400.0))
    add_block!(system, "tank", ThermalNetworkBlock(network))
    connect!(system, ("left", 1), ("rod", 1))
    connect!(system, ("tank", 1), ("rod", 2))
    connect!(system, ("rod", 2), ("tank", 1))
    return system
end

function build_fixed_boundary_rod_cosimulation()
    grid = UniformGrid1D(1.0, 20)
    rod = HeatRodBlock(grid, 1.0, 1.0, 1.0, x -> 0.0,
        x -> 300 + 100 * sin(pi * x), CrankNicolson(), 5)
    system = BlockSystem()
    add_block!(system, "rod", rod)
    add_block!(system, "boundary", Constant(300.0))
    connect!(system, ("boundary", 1), ("rod", 1))
    connect!(system, ("boundary", 1), ("rod", 2))
    return system
end

function rod_tank_reference(t_s)
    N = 10
    dx = 1.0 / N
    cell_capacity_J_K = 1.0e5 * 0.01 * dx
    tank_capacity_J_K = 2000.0
    conductance_W_K = 100.0 * 0.01 / dx
    boundary_conductance_W_K = 2 * conductance_W_K
    system_matrix = zeros(N + 1, N + 1)
    forcing_K_s = zeros(N + 1)
    # 각 셀은 C_i dT_i/dt = Σ G_ij (T_j - T_i)를 만족한다.
    for i in 1:N
        if i > 1
            system_matrix[i, i - 1] += conductance_W_K / cell_capacity_J_K
            system_matrix[i, i] -= conductance_W_K / cell_capacity_J_K
        end
        if i < N
            system_matrix[i, i + 1] += conductance_W_K / cell_capacity_J_K
            system_matrix[i, i] -= conductance_W_K / cell_capacity_J_K
        end
    end
    system_matrix[1, 1] -= boundary_conductance_W_K / cell_capacity_J_K
    forcing_K_s[1] = boundary_conductance_W_K * 400.0 / cell_capacity_J_K
    system_matrix[N, N] -= boundary_conductance_W_K / cell_capacity_J_K
    system_matrix[N, N + 1] += boundary_conductance_W_K / cell_capacity_J_K
    system_matrix[N + 1, N] += boundary_conductance_W_K / tank_capacity_J_K
    system_matrix[N + 1, N + 1] -= boundary_conductance_W_K / tank_capacity_J_K
    # 기준해만 선형대수 라이브러리로 계산한다: X = X_ss + exp(Mt)(X0-X_ss).
    steady_K = -(system_matrix \ forcing_K_s)
    return steady_K + exp(system_matrix * t_s) * (fill(300.0, N + 1) - steady_K)
end

function build_monolithic_rod_tank()
    N = 10
    dx = 1.0 / N
    network = ThermalNetwork()
    for i in 1:N
        add_component!(network, "mass_$i", ThermalCapacitor(1.0e5 * 0.01 * dx, 300.0), "cell_$i")
        add_temperature_output!(network, "cell_$i")
    end
    add_component!(network, "tank_mass", ThermalCapacitor(2000.0, 300.0), "tank")
    add_temperature_output!(network, "tank")
    for i in 1:(N - 1)
        add_component!(network, "wall_$i", ThermalResistor(dx / (100.0 * 0.01)),
            "cell_$i", "cell_$(i + 1)")
    end
    add_component!(network, "left_wall", ThermalResistor(dx / (2 * 100.0 * 0.01)), "left", "cell_1")
    add_component!(network, "right_wall", ThermalResistor(dx / (2 * 100.0 * 0.01)), "cell_$N", "tank")
    add_component!(network, "boundary", FixedTemperature(400.0), "left")
    system = BlockSystem()
    add_block!(system, "monolithic", ThermalNetworkBlock(network))
    return system
end

@testset "막대 장 블록 연동 해석" begin
    # 벤치마크 1: 동일한 CN 50단계, 절대 온도 차이 < 1e-12 K.
    result = simulate(build_fixed_boundary_rod_cosimulation(), RK4(); t_end=0.1, n_steps=10)
    steady = SteadyHeat1D(UniformGrid1D(1.0, 20), 1.0, x -> 0.0, 300.0, 300.0)
    problem = TransientHeat1D(steady, 1.0, x -> 300 + 100 * sin(pi * x), 0.1, 50)
    block_error_K = maximum(abs.(result.outputs["rod"][3:end, end] - solve(problem, CrankNicolson())))
    println("Rod solver macro steps: 10 substeps: 5 maximum error [K]: ", block_error_K, " orders: not applicable")
    @test block_error_K < 1e-12

    # 벤치마크 2: 일체형 해는 같은 공간 이산화를 사용하므로 연동·시간 오차만 남는다.
    reference_K = rod_tank_reference(1000.0)
    result = simulate(build_monolithic_rod_tank(), RK4(); t_end=1000.0, n_steps=1000)
    monolithic_error_K = maximum(abs.(result.outputs["monolithic"][:, end] - reference_K))
    println("Rod monolithic RK4 steps: 1000 maximum error [K]: ", monolithic_error_K, " orders: not applicable")
    @test monolithic_error_K < 1e-9
    steps = [20, 40, 80, 160]
    errors_K = Float64[]
    for n in steps
        result = simulate(build_rod_tank_cosimulation(), RK4(); t_end=1000.0, n_steps=n)
        push!(errors_K, abs(signal(result, "tank")[end] - reference_K[end]))
    end
    orders = observed_order(1000.0 ./ steps, errors_K)
    println("Rod tank RK4 macro steps: ", steps, " errors [K]: ", errors_K, " orders: ", orders)
    @test all(0.95 .<= orders .<= 1.05)
    @test errors_K[end] < 0.1

    # 벤치마크 3: ΔE_rod,j = H(Q_left,j - Q_right,j).
    # 탱크는 직전 출력으로 전진하므로 ΔE_tank,j = H Q_right,j-1이다.
    # 둘을 더하면 Δ(E_rod + E_tank + H Q_right)_j = H Q_left,j다.
    # 따라서 누적 유입 H ΣQ_left를 빼면 초기 에너지와 같아야 한다.
    result = simulate(build_rod_tank_cosimulation(), RK4(); t_end=1000.0, n_steps=80)
    macro_dt_s = 1000.0 / 80
    rod_energy_J = 1.0e5 * 0.01 * 0.1 .* vec(sum(result.outputs["rod"][3:end, :]; dims=1))
    tank_energy_J = 2000.0 .* signal(result, "tank")
    delayed_energy_J = macro_dt_s .* signal(result, "rod", 2)
    supplied_energy_J = macro_dt_s .* cumsum(signal(result, "rod", 1))
    corrected_energy_J = rod_energy_J + tank_energy_J + delayed_energy_J - supplied_energy_J
    energy_error = maximum(abs.(corrected_energy_J .- corrected_energy_J[1])) / corrected_energy_J[1]
    println("Rod tank energy macro steps: 80 maximum relative error: ", energy_error, " orders: not applicable")
    @test energy_error < 1e-12

    # 벤치마크 4: 유일한 고정 경계가 400 K이고 열원이 없으므로 정상 온도는 모두 400 K다.
    result = simulate(build_rod_tank_cosimulation(), RK4(); t_end=1.0e5, n_steps=1000)
    final_K = [result.outputs["rod"][3:end, end]; signal(result, "tank")[end]]
    steady_error_K = maximum(abs.(final_K .- 400.0))
    println("Rod tank steady macro steps: 1000 maximum error [K]: ", steady_error_K, " orders: not applicable")
    @test steady_error_K < 1e-6
end
