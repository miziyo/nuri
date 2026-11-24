# 격자와 제어 건물의 구조를 검증하고, 혼합 대수 루프를 벤치마크와 공유한다.

function speed_test_grid_node(column, row)
    return "n$(column)_$(row)"
end

function speed_test_grid_network(n; add_outputs=true)
    network = ThermalNetwork()
    spacing = 1 / (n + 1)
    resistance = ThermalResistor(spacing^2)
    # 이산 라플라시안의 첫 고유모드로 초기 온도를 정한다.
    for row in 1:n
        for column in 1:n
            initial_K = 300 + 100 * sin(pi * column * spacing) * sin(pi * row * spacing)
            add_component!(network, "C$(column)_$(row)", ThermalCapacitor(1.0, initial_K),
                speed_test_grid_node(column, row))
        end
    end
    add_component!(network, "ambient", FixedTemperature(300.0), "amb")
    for row in 1:n
        for column in 1:n
            node = speed_test_grid_node(column, row)
            # 내부 간선은 오른쪽과 위쪽만 추가하고, 바깥쪽 면은 고정 온도에 연결한다.
            if column < n
                add_component!(network, "Rx$(column)_$(row)", resistance, node,
                    speed_test_grid_node(column + 1, row))
            end
            if row < n
                add_component!(network, "Ry$(column)_$(row)", resistance, node,
                    speed_test_grid_node(column, row + 1))
            end
            if column == 1
                add_component!(network, "Bw$row", resistance, node, "amb")
            end
            if column == n
                add_component!(network, "Be$row", resistance, node, "amb")
            end
            if row == 1
                add_component!(network, "Bs$column", resistance, node, "amb")
            end
            if row == n
                add_component!(network, "Bn$column", resistance, node, "amb")
            end
        end
    end
    if add_outputs
        for row in 1:n
            for column in 1:n
                add_temperature_output!(network, speed_test_grid_node(column, row))
            end
        end
    end
    return network
end

function speed_test_grid_system(n)
    system = BlockSystem()
    add_block!(system, "grid", ThermalNetworkBlock(speed_test_grid_network(n)))
    return system
end

function speed_test_building(N)
    network = ThermalNetwork()
    for i in 1:N
        initial_K = 283.15 + 10 * (i - 1) / max(N - 1, 1)
        add_component!(network, "C$i", ThermalCapacitor(1.0e5, initial_K), "room$i")
    end
    add_component!(network, "outside", FixedTemperature(273.15), "out")
    for i in 1:N
        if i < N
            add_component!(network, "W$i", ThermalResistor(0.01), "room$i", "room$(i + 1)")
        end
        add_component!(network, "O$i", ThermalResistor(0.02), "room$i", "out")
        add_component!(network, "H$i", ControlledHeatSource(), "room$i")
        add_temperature_output!(network, "room$i")
    end
    system = BlockSystem()
    add_block!(system, "house", ThermalNetworkBlock(network))
    for i in 1:N
        setpoint_K = 288.15 + 7 * ((i * 37) % N) / N
        # 방의 열원은 설정 온도와 실내 온도 차이에 비례한다.
        add_block!(system, "set$i", Constant(setpoint_K))
        add_block!(system, "err$i", Sum([1, -1]))
        add_block!(system, "ctl$i", Gain(200.0))
        connect!(system, ("set$i", 1), ("err$i", 1))
        connect!(system, ("house", i), ("err$i", 2))
        connect!(system, ("err$i", 1), ("ctl$i", 1))
        connect!(system, ("ctl$i", 1), ("house", i))
    end
    return system
end

function speed_mixed_thermal_network()
    network = ThermalNetwork()
    add_component!(network, "mass_first", ThermalCapacitor(30.0, 330.0), "first")
    add_component!(network, "mass_middle", ThermalCapacitor(40.0, 320.0), "middle")
    add_component!(network, "mass_last", ThermalCapacitor(50.0, 310.0), "last")
    add_component!(network, "fixed", FixedTemperature(295.0), "ambient")
    add_component!(network, "boundary_input", ControlledTemperature(), "boundary")
    add_component!(network, "first_wall", ThermalResistor(1.0), "first", "junction_a")
    add_component!(network, "middle_wall", ThermalResistor(1.2), "middle", "junction_b")
    add_component!(network, "junction_wall", ThermalResistor(0.5), "junction_a", "junction_b")
    add_component!(network, "boundary_wall", ThermalResistor(0.7), "junction_a", "boundary")
    add_component!(network, "last_wall", ThermalResistor(0.8), "last", "ambient")
    add_component!(network, "radiation", ThermalRadiation(0.25, 0.7), "junction_b", "ambient")
    add_component!(network, "junction_input", ControlledHeatSource(), "junction_b")
    add_temperature_output!(network, "junction_a")
    add_temperature_output!(network, "first")
    add_temperature_output!(network, "ambient")
    add_temperature_output!(network, "boundary")
    add_temperature_output!(network, "junction_b")
    add_heat_flow_output!(network, "first_wall")
    add_heat_flow_output!(network, "last_wall")
    return network
end

function speed_mixed_thermal_system()
    system = BlockSystem()
    add_block!(system, "thermal", ThermalNetworkBlock(speed_mixed_thermal_network()))
    add_block!(system, "temperature_gain", Gain(-0.0005))
    add_block!(system, "boundary", Integrator(310.0))
    add_block!(system, "flow_gain", Gain(0.2))
    # 적분기 상태는 경계 온도를, 순간 열유량 되먹임은 대수 열원의 값을 정한다.
    connect!(system, ("thermal", 1), ("temperature_gain", 1))
    connect!(system, ("temperature_gain", 1), ("boundary", 1))
    connect!(system, ("boundary", 1), ("thermal", 1))
    connect!(system, ("thermal", 6), ("flow_gain", 1))
    connect!(system, ("flow_gain", 1), ("thermal", 2))
    return system
end
