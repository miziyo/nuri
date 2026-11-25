# 작업 013의 블록 시스템 속도 비교 모델과 정확한 해를 정의한다.
# Simulink/Simscape 모델(benchmarks/matlab/simscape_*.m)과 같은 값과 같은 정확도 정의를 쓴다.

using NuriSystem
# 행렬 지수 exp(::Matrix)는 LinearAlgebra가 정의한다.
import LinearAlgebra

# 2D 열 격자: 절점 n×n, 간격 h = 1/(n+1), 열용량 C = 1 J/K, 이웃 사이와 경계 열저항 R = h² K/W.
# 경계 절점은 같은 R로 300 K 고정 절점에 연결된다. 그러면 절점 온도는 2D 5점 차분 열전도와 같다.
#     dT_ij/dt = (T_{i+1,j} + T_{i−1,j} + T_{i,j+1} + T_{i,j−1} − 4 T_ij) / h²
# 초기 편차 100 sin(πx) sin(πy)는 이산 라플라시안의 고유벡터다.
#     T_ij(t) = 300 + 100 sin(π i h) sin(π j h) exp(−λ t),   λ = (8/h²) sin²(π h/2)
function grid_node_name(i, j)
    return "n$(i)_$(j)"
end

function grid_initial_temperature_K(i, j, h)
    return 300 + 100 * sin(pi * i * h) * sin(pi * j * h)
end

function grid_decay_rate_1_s(n)
    h = 1 / (n + 1)
    return (8 / h^2) * sin(pi * h / 2)^2
end

function heat_grid_network(n)
    h = 1 / (n + 1)
    resistance_K_W = h^2
    network = ThermalNetwork()
    for j in 1:n
        for i in 1:n
            capacitor = ThermalCapacitor(1.0, grid_initial_temperature_K(i, j, h))
            add_component!(network, "C$(i)_$(j)", capacitor, grid_node_name(i, j))
        end
    end
    add_component!(network, "ambient", FixedTemperature(300.0), "amb")
    for j in 1:n
        for i in 1:n
            node = grid_node_name(i, j)
            if i < n
                add_component!(network, "Rx$(i)_$(j)", ThermalResistor(resistance_K_W), node, grid_node_name(i + 1, j))
            end
            if j < n
                add_component!(network, "Ry$(i)_$(j)", ThermalResistor(resistance_K_W), node, grid_node_name(i, j + 1))
            end
            if i == 1
                add_component!(network, "Bw$(j)", ThermalResistor(resistance_K_W), node, "amb")
            end
            if i == n
                add_component!(network, "Be$(j)", ThermalResistor(resistance_K_W), node, "amb")
            end
            if j == 1
                add_component!(network, "Bs$(i)", ThermalResistor(resistance_K_W), node, "amb")
            end
            if j == n
                add_component!(network, "Bn$(i)", ThermalResistor(resistance_K_W), node, "amb")
            end
        end
    end
    # Simscape 기준과 같게 모든 절점 온도를 출력한다 (포트 번호 = i + (j−1) n).
    for j in 1:n
        for i in 1:n
            add_temperature_output!(network, grid_node_name(i, j))
        end
    end
    return network
end

function heat_grid_system(n)
    system = BlockSystem()
    add_block!(system, "grid", ThermalNetworkBlock(heat_grid_network(n)))
    return system
end

# scd = −log10(max_ij |T_ij − T_exact,ij| / |T_exact,ij − 300|), t = 0.1 s.
function heat_grid_scd(result, n; t_end_s=0.1)
    h = 1 / (n + 1)
    decay = exp(-grid_decay_rate_1_s(n) * t_end_s)
    final_K = result.outputs["grid"][:, end]
    worst = 0.0
    for j in 1:n
        for i in 1:n
            port = i + (j - 1) * n
            exact_deviation_K = (grid_initial_temperature_K(i, j, h) - 300) * decay
            error_K = abs(final_K[port] - 300 - exact_deviation_K)
            worst = max(worst, error_K / abs(exact_deviation_K))
        end
    end
    return -log10(worst)
end

# 건물: 방 N개가 한 줄로 벽(R_wall)으로 이어지고, 방마다 바깥(273.15 K)과 R_out으로 이어진다.
# 방마다 비례 제어기가 히터 열량 Q_i = k (T_set,i − T_i) [W]를 준다.
#     C dT_i/dt = (T_out − T_i)/R_out + Σ_이웃 (T_j − T_i)/R_wall + k (T_set,i − T_i)
const BUILDING_CAPACITY_J_K = 1.0e5
const BUILDING_WALL_RESISTANCE_K_W = 0.01
const BUILDING_OUTER_RESISTANCE_K_W = 0.02
const BUILDING_GAIN_W_K = 200.0
const BUILDING_OUTSIDE_K = 273.15

function building_initial_temperature_K(i, N)
    return 283.15 + 10 * (i - 1) / max(N - 1, 1)
end

# 방마다 다른 설정 온도 15~22 °C.
function building_setpoint_K(i, N)
    return 288.15 + 7 * ((i * 37) % N) / N
end

function building_system(N)
    network = ThermalNetwork()
    for i in 1:N
        capacitor = ThermalCapacitor(BUILDING_CAPACITY_J_K, building_initial_temperature_K(i, N))
        add_component!(network, "C$i", capacitor, "room$i")
    end
    add_component!(network, "outside", FixedTemperature(BUILDING_OUTSIDE_K), "out")
    for i in 1:N
        if i < N
            add_component!(network, "W$i", ThermalResistor(BUILDING_WALL_RESISTANCE_K_W), "room$i", "room$(i + 1)")
        end
        add_component!(network, "O$i", ThermalResistor(BUILDING_OUTER_RESISTANCE_K_W), "room$i", "out")
        add_component!(network, "H$i", ControlledHeatSource(), "room$i")
    end
    for i in 1:N
        add_temperature_output!(network, "room$i")
    end
    system = BlockSystem()
    add_block!(system, "house", ThermalNetworkBlock(network))
    for i in 1:N
        add_block!(system, "set$i", Constant(building_setpoint_K(i, N)))
        add_block!(system, "err$i", Sum([1, -1]))
        add_block!(system, "ctl$i", Gain(BUILDING_GAIN_W_K))
        connect!(system, ("set$i", 1), ("err$i", 1))
        connect!(system, ("house", i), ("err$i", 2))
        connect!(system, ("err$i", 1), ("ctl$i", 1))
        connect!(system, ("ctl$i", 1), ("house", i))
    end
    return system
end

# 선형 계 dT/dt = A T + b의 정확한 해를 확장 행렬의 지수로 구한다.
#     [T(t); 1] = exp([A b; 0 0] t) [T(0); 1]
function building_exact_K(N, t_end_s)
    A = zeros(N, N)
    b = zeros(N)
    initial_K = zeros(N)
    for i in 1:N
        initial_K[i] = building_initial_temperature_K(i, N)
        A[i, i] = -(1 / BUILDING_OUTER_RESISTANCE_K_W + BUILDING_GAIN_W_K)
        b[i] = BUILDING_OUTSIDE_K / BUILDING_OUTER_RESISTANCE_K_W + BUILDING_GAIN_W_K * building_setpoint_K(i, N)
        if i > 1
            A[i, i] -= 1 / BUILDING_WALL_RESISTANCE_K_W
            A[i, i - 1] = 1 / BUILDING_WALL_RESISTANCE_K_W
        end
        if i < N
            A[i, i] -= 1 / BUILDING_WALL_RESISTANCE_K_W
            A[i, i + 1] = 1 / BUILDING_WALL_RESISTANCE_K_W
        end
    end
    augmented = [A b; zeros(1, N + 1)] / BUILDING_CAPACITY_J_K
    propagator = exp(augmented * t_end_s)
    return propagator[1:N, 1:N] * initial_K + propagator[1:N, end]
end

# scd = −log10(max_i |T_i − T_exact,i| / |T_exact,i − T_out|), t = 600 s.
function building_scd(result, N; t_end_s=600.0)
    exact_K = building_exact_K(N, t_end_s)
    worst = 0.0
    for i in 1:N
        error_K = abs(result.outputs["house"][i, end] - exact_K[i])
        worst = max(worst, error_K / abs(exact_K[i] - BUILDING_OUTSIDE_K))
    end
    return -log10(worst)
end

# Modelica.Thermal.HeatTransfer.Examples.TwoMasses: C = 15 J/K 두 개, R = 0.1 K/W (G = 10 W/K).
#     T_1,2(t) = 323.15 ± 50 exp(−2 t/(R C)),  t = 1 s에서 지수 = −4/3
function two_masses_system()
    network = ThermalNetwork()
    add_component!(network, "mass1", ThermalCapacitor(15.0, 373.15), "a")
    add_component!(network, "mass2", ThermalCapacitor(15.0, 273.15), "b")
    add_component!(network, "conduction", ThermalResistor(0.1), "a", "b")
    add_temperature_output!(network, "a")
    add_temperature_output!(network, "b")
    system = BlockSystem()
    add_block!(system, "masses", ThermalNetworkBlock(network))
    return system
end

# scd = −log10(max |T − T_exact| / 50 exp(−4/3)), t = 1 s.
function two_masses_scd(result)
    deviation_K = 50 * exp(-4 / 3)
    first_error_K = abs(result.outputs["masses"][1, end] - (323.15 + deviation_K))
    second_error_K = abs(result.outputs["masses"][2, end] - (323.15 - deviation_K))
    return -log10(max(first_error_K, second_error_K) / deviation_K)
end

# 비교할 모델 목록: (이름, 크기, 만드는 함수, 종료 시각 [s], 정확도 함수).
function system_speed_models(; grid_sizes=(10, 20, 30, 50, 70, 100), building_sizes=(10, 20, 50, 100))
    models = Any[]
    push!(models, (model="two_masses", size=2, build=two_masses_system, t_end_s=1.0, scd=two_masses_scd))
    for N in building_sizes
        push!(models, (model="building", size=N, build=() -> building_system(N), t_end_s=600.0,
            scd=result -> building_scd(result, N)))
    end
    for n in grid_sizes
        push!(models, (model="heat_grid", size=n * n, build=() -> heat_grid_system(n), t_end_s=0.1,
            scd=result -> heat_grid_scd(result, n)))
    end
    return models
end

const SYSTEM_SPEED_TOLERANCES = [10.0^-k for k in 3:8]
