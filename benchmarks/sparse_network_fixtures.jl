# 작업 022의 전기 RC 격자와 닫힌 해를 정의한다.
module SparseNetworkFixtures

using NuriNetwork
using NuriSystem

export rc_grid_network, rc_grid_system, rc_grid_scd

rc_grid_node(i, j) = "n$(i)_$(j)"

function rc_grid_initial_deviation_V(i, j, h)
    return 100 * sin(pi * i * h) * sin(pi * j * h)
end

function rc_grid_network(n; series_resistance_Ohm=0.0, ambient_V=300.0)
    h = 1 / (n + 1)
    resistance_Ohm = h^2
    network = PhysicalNetwork()
    add_component!(network, "ambient", DCVoltageSource(ambient_V), "amb", "ground")
    for j in 1:n, i in 1:n
        initial_voltage_V = ambient_V + rc_grid_initial_deviation_V(i, j, h)
        capacitor = Capacitor(; capacitance_F=1.0, series_resistance_Ohm, initial_voltage_V)
        add_component!(network, "C$(i)_$(j)", capacitor, rc_grid_node(i, j), "ground")
    end

    # 네 방향 경계에는 각각 같은 R을 연결한다. 모서리에는 두 개가 붙는다.
    for j in 1:n, i in 1:n
        node = rc_grid_node(i, j)
        resistor = Resistor(resistance_Ohm)
        if i < n
            add_component!(network, "Rx$(i)_$(j)", resistor, node, rc_grid_node(i + 1, j))
        end
        if j < n
            add_component!(network, "Ry$(i)_$(j)", resistor, node, rc_grid_node(i, j + 1))
        end
        if i == 1
            add_component!(network, "Bw$j", resistor, node, "amb")
        end
        if i == n
            add_component!(network, "Be$j", resistor, node, "amb")
        end
        if j == 1
            add_component!(network, "Bs$i", resistor, node, "amb")
        end
        if j == n
            add_component!(network, "Bn$i", resistor, node, "amb")
        end
    end
    for j in 1:n, i in 1:n
        add_component!(network, "V$(i)_$(j)", VoltageSensor(), rc_grid_node(i, j), "ground")
    end
    return network
end

function rc_grid_system(n; series_resistance_Ohm=0.0)
    system = BlockSystem()
    network = rc_grid_network(n; series_resistance_Ohm)
    add_block!(system, "grid", NetworkBlock(network; linear_solver=:sparse))
    return system
end

function rc_grid_scd(result, n; t_end_s=0.1, series_resistance_Ohm=0.0, ambient_V=300.0)
    h = 1 / (n + 1)
    decay_rate_1_s = (8 / h^2) * sin(pi * h / 2)^2
    # e = x + r q, q = C dx/dt이므로 센서는 상태 편차의 1/(1+rμ)배를 읽는다.
    reduction = 1 + series_resistance_Ohm * decay_rate_1_s
    decay = exp(-decay_rate_1_s / reduction * t_end_s) / reduction
    final_V = view(result.outputs["grid"], :, size(result.outputs["grid"], 2))
    worst = 0.0
    for j in 1:n, i in 1:n
        exact_V = rc_grid_initial_deviation_V(i, j, h) * decay
        port = i + (j - 1) * n
        error_V = final_V[port] - ambient_V - exact_V
        worst = max(worst, abs(error_V / exact_V))
    end
    return -log10(worst)
end

end
