# 작업 190: 위·아래 스위치가 같은 순간에 바뀔 때 한쪽의 전환을 놓치지 않는지 검증한다.

using NuriODE: BDF, NDF

# 위 게이트는 u, 아래 게이트는 2 V_th − u다. 두 감시 함수는 같은 순간에 반올림만큼 다른 값으로 0을 지난다.
# `gate_path`는 스위치 입력의 출처다: :direct는 신호 그대로, :sensor는 회로의 전압 센서 출력 (대수 고리),
# :floating은 위 게이트가 하프 브리지처럼 중간 마디에 떠 있어 전환 때 센서 값이 반올림만큼 뛰는 대수 고리다.
function complementary_switch_system(switch, threshold_V, gate_path, phase_rad)
    network = PhysicalNetwork()
    upper_reference = gate_path === :floating ? "a" : "ground"
    add_component!(network, "upper_gate", ControlledVoltageSource(), "g1", upper_reference)
    add_component!(network, "lower_gate", ControlledVoltageSource(), "g2", "ground")
    add_component!(network, "upper_sensor", VoltageSensor(), "g1", upper_reference)
    add_component!(network, "lower_sensor", VoltageSensor(), "g2", "ground")
    add_component!(network, "upper_leak", Resistor(; resistance_Ohm=1e6), "g1", "ground")
    add_component!(network, "lower_leak", Resistor(; resistance_Ohm=1e6), "g2", "ground")
    add_component!(network, "supply", DCVoltageSource(; voltage_V=400), "p", "ground")
    add_component!(network, "supply_current", CurrentSensor(), "p", "p1")
    add_component!(network, "upper", switch, "p1", "a")
    add_component!(network, "lower", switch, "a", "ground")
    add_component!(network, "output_voltage", VoltageSensor(), "a", "ground")
    add_component!(network, "load_r", Resistor(; resistance_Ohm=10), "a", "b")
    add_component!(network, "load_l", Inductor(; inductance_H=1e-2, parallel_conductance_S=0), "b", "ground")
    bias_V = threshold_V - 1 + 0.65 * phase_rad
    system = BlockSystem()
    add_block!(system, "upper", SineWave(; amplitude=10, bias=bias_V, frequency_Hz=50, phase_rad))
    add_block!(system, "lower", SineWave(; amplitude=-10, bias=2 * threshold_V - bias_V, frequency_Hz=50, phase_rad))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("upper", 1), ("net", 1))
    connect!(system, ("lower", 1), ("net", 2))
    if gate_path === :direct
        connect!(system, ("upper", 1), ("net", 3))
        connect!(system, ("lower", 1), ("net", 4))
    else
        connect!(system, ("net", 1), ("net", 3))
        connect!(system, ("net", 2), ("net", 4))
    end
    return system
end

# 스위치가 u의 부호대로 바뀌면 중간 마디 전압은 u > V_th에서 400 V, 아니면 0 V다. 가장 큰 상대 오차를 돌려준다.
# 두 스위치가 함께 켜지면 200 V, 함께 꺼지면 부하가 정한 값이 된다. 전환 순간에 가까운 기록 점은 뺀다.
function output_voltage_error(system, threshold_V, method, n_steps)
    result = simulate(system, method; t_end=0.05, n_steps)
    gate_V = result.outputs["upper"][1, :]
    voltage_V = result.outputs["net"][4, :]
    error = 0.0
    for k in eachindex(gate_V)
        if abs(gate_V[k] - threshold_V) > 0.05
            expected_V = gate_V[k] > threshold_V ? 400.0 : 0.0
            error = max(error, abs(voltage_V[k] - expected_V) / 400)
        end
    end
    return error
end

@testset "190 같은 순간에 바뀌는 스위치" begin
    @testset "1. 문턱 감시 함수" begin
        guard = NuriNetwork.threshold_guard
        @test guard(0.5, false) == 0.5
        @test guard(0.5, true) == -0.5
        # 신호가 정확히 문턱이면 꺼짐이다. 켜짐에서만 양수를 준다.
        @test guard(0.0, false) == 0
        @test guard(0.0, true) > 0
        for component in (ElectricalSwitch(), SPDTSwitch(), SwitchingDevice(), HBridge(), EEComparator())
            @test all(==(1), guard_directions(component))
            @test crosses_from_rest(component)
        end
    end

    @testset "2. 한쪽만 켜진다" begin
        variable_methods = [M(; relative_tolerance=1e-8, absolute_tolerance=1e-10) for M in (DormandPrince, BDF, NDF)]
        switches = (ElectricalSwitch(; threshold=6, closed_resistance_Ohm=1e-3, open_conductance_S=1e-6),
            SwitchingDevice(; threshold_V=6),
            GangedSwitch(; port_count=2, closed_branches=((1, 2),), threshold=6, closed_resistance_Ohm=1e-3,
                open_conductance_S=1e-6))
        for switch in switches, gate_path in (:direct, :sensor, :floating), phase_rad in 0.6:0.6:6.0
            for method in variable_methods
                system = complementary_switch_system(switch, 6.0, gate_path, phase_rad)
                @test output_voltage_error(system, 6.0, method, 97) < 1e-3
            end
            # :floating은 두 스위치가 모두 꺼진 짧은 순간이 강성이라 양함수 고정 간격 적분법으로 풀지 않는다.
            if gate_path !== :floating
                system = complementary_switch_system(switch, 6.0, gate_path, phase_rad)
                @test output_voltage_error(system, 6.0, RK4(), 2000) < 1e-3
            end
        end
    end

    @testset "3. H-브리지 여러 개의 시작 모드" begin
        # 브리지마다 PWM, REV, BRK 모드 세 개가 시작에서 함께 켜진다.
        network = PhysicalNetwork()
        add_component!(network, "control", DCVoltageSource(; voltage_V=5), "c", "ground")
        for k in 1:8
            add_component!(network, "bridge$k", HBridge(), "c", "ground", "c", "c", "p", "m")
        end
        add_component!(network, "load", Resistor(; resistance_Ohm=10), "p", "m")
        add_component!(network, "reference", Resistor(; resistance_Ohm=1), "m", "ground")
        block = NetworkBlock(network)
        work = NuriSystem.simulation_internal_state(block)
        NuriNetwork.settle_network_modes!(work, block, Float64[], Float64[], 0.0)
        @test count(==(7), work.modes) == 8
    end
end
