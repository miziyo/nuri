# 작업 193: 접합 용량이 pF인 회로가 0 상태에서 큰 전류로 시작해도 풀이가 멈추지 않는지 검증한다.

using NuriODE: BDF, NDF

# NPN과 PNP를 서로 물린 사이리스터 등가 회로다. 처음 상태는 모두 0이고 t = 0부터 양극 전원 12 V와 100 Ω을 건다.
# 접합 전압의 처음 기울기는 1e10 V/s 정도라서 1e-6 s Euler 시험점의 접합 전압은 수천 V가 된다.
# `with_switch`이면 사건이 있는 풀이 경로를 쓰도록 스위치 하나를 더한다.
function transistor_pair_system(; with_switch=false)
    network = PhysicalNetwork()
    junctions = (; junction_capacitance=true, CJE=5e-12, CJC=5e-12, RB=10)
    add_component!(network, "npn", SpiceNPN(; junctions...), "g", "n", "ground", "ground")
    add_component!(network, "pnp", SpicePNP(; junctions...), "n", "g", "a", "ground")
    add_component!(network, "gate_resistor", Resistor(; resistance_Ohm=1e3), "g", "ground")
    add_component!(network, "anode_resistor", Resistor(; resistance_Ohm=100), "s", "a")
    add_component!(network, "supply", DCVoltageSource(; voltage_V=12), "s", "ground")
    add_component!(network, "gate_voltage", VoltageSensor(), "g", "ground")
    add_component!(network, "anode_voltage", VoltageSensor(), "a", "ground")
    system = BlockSystem()
    if with_switch
        add_component!(network, "switch", ElectricalSwitch(), "s", "ground")
        add_block!(system, "off", Constant(0.0))
    end
    add_block!(system, "net", NetworkBlock(network))
    if with_switch
        connect!(system, ("off", 1), ("net", 1))
    end
    return system
end

@testset "193 pF 접합 용량의 0 상태 시작" begin
    # 정상 상태는 시작 방법과 관계가 없다. 짧은 모의 (시험점이 물리 범위 안)의 값과 비교한다.
    method(M) = M(; relative_tolerance=1e-7, absolute_tolerance=1e-9)
    settled = simulate(transistor_pair_system(), method(BDF); t_end=1e-6, n_steps=10).outputs["net"][:, end]
    @test 1.3 < settled[2] < 1.6
    for M in (BDF, NDF), with_switch in (false, true), t_end in (1e-3, 100.0)
        result = simulate(transistor_pair_system(; with_switch), method(M); t_end, n_steps=5)
        @test result.outputs["net"][:, end] ≈ settled rtol = 1e-6
    end
end
