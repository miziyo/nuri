# 시제품 017b: 명세 테스트의 기댓값을 FastNetworkBlock으로 미리 확인한다.
#   차단형 지수 다이오드의 시작 (방향 0 감시 함수가 v = 0에서 올라감)
#   테스트 4 (다) (라) (마), 테스트 6 지수, 테스트 12 분해 횟수와 할당
# 사용 (저장소 최상위): julia --project=. prototypes/017-electrical-diode/spec_value_check.jl

using Printf
import NuriSystem
using NuriSystem: BlockSystem, add_block!, connect!, simulate, Constant, Integrator
using NuriODE: DormandPrince, BDF, NDF
include(joinpath(@__DIR__, "network_block_fast.jl"))
include(joinpath(@__DIR__, "network_components_017b.jl"))

const THERMAL_VOLTAGE_25C = 1.380649e-23 * 298.15 / 1.602176634e-19
nodes(network, n) = [add_node!(network, Electrical, "n$k") for k in 1:n]
single(network) = (system = BlockSystem(); add_block!(system, "net", FastNetworkBlock(network)); system)
methods = [("DOPRI5", DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)),
           ("BDF", BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)),
           ("NDF", NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11))]

println("(1) 테스트 7 (나)의 다이오드를 바꿔 본다: 사인 - 100 Ω - 1 mH - 센서 - d, d에 1 MΩ과 다이오드")
function sine_network(diode)
    network = Network(); n = nodes(network, 4)
    add_component!(network, "V", ACVoltageSource(1.0, 0.0, 1e3), n[1], 0)
    add_component!(network, "R", Resistor(100.0), n[1], n[2])
    add_component!(network, "L", SeriesInductor(1e-3, 0.0, 0.0, 0.0), n[2], n[3])
    add_component!(network, "A", CurrentSensor(), n[3], n[4])
    add_component!(network, "R2", Resistor(1e6), n[4], 0)
    add_component!(network, "D", diode, n[4], 0)
    add_component!(network, "Vd", VoltageSensor(), n[4], 0)
    return finalize!(network)
end
for (label, diode) in [("이상", IdealDiode()), ("지수 차단형 (I_S 1e-8, 26 mV)", ExponentialDiode(1e-8, 26e-3; reverse_cutoff=true)),
                       ("지수 전체 (같은 값)", ExponentialDiode(1e-8, 26e-3))]
    for (name, method) in methods
        prepare_start_probe!(1e-3)
        system = single(sine_network(diode))
        if NuriSystem.n_events(system.blocks[1]) > 0
            result, _ = NuriSystem.simulate_events(system, method; t_end=1e-3, n_steps=100)
        else
            result = simulate(system, method; t_end=1e-3, n_steps=100)
        end
        times = [e.time_s for e in result.events]
        @printf("  %-28s %-6s 사건 %d 처음 %s, 최대 전류 %.4e A, 기록 2의 전류 %.3e A\n", label, name, length(times),
            isempty(times) ? "-" : @sprintf("%.4e", times[1]), maximum(result.outputs["net"][1, :]), result.outputs["net"][1, 2])
    end
end
# 차단형과 전체 곡선은 v > 0에서 같은 식이다. 시작 모드가 맞으면 두 결과가 거의 같아야 한다 (v ≤ 0의 I_S 역전류 차이만).
let
    prepare_start_probe!(1e-3)
    a, _ = NuriSystem.simulate_events(single(sine_network(ExponentialDiode(1e-8, 26e-3; reverse_cutoff=true))), methods[2][2]; t_end=1e-3, n_steps=100)
    prepare_start_probe!(1e-3)
    b = simulate(single(sine_network(ExponentialDiode(1e-8, 26e-3))), methods[2][2]; t_end=1e-3, n_steps=100)
    @printf("  차단형 대 전체 곡선 전류 최대 차이 %.2e A\n", maximum(abs.(a.outputs["net"][1, :] .- b.outputs["net"][1, :])))
end

println("(2) 테스트 4 종속 상태 (다) (라) (마)")
function try_run(label, network)
    try
        prepare_start_probe!(10e-3)
        simulate(single(network), methods[2][2]; t_end=10e-3, n_steps=100)
        println("  $label: 오류 없이 풀림")
    catch err
        println("  $label: ", first(sprint(showerror, err), 120))
    end
end
let network = Network(); n = nodes(network, 2)
    add_component!(network, "V", DCVoltageSource(1.0), n[1], 0)
    add_component!(network, "L1", SeriesInductor(1e-3, 0.0, 0.0, 0.0), n[1], n[2])
    add_component!(network, "L2", SeriesInductor(2e-3, 0.0, 0.0, 0.0), n[2], 0)
    try_run("(다) 직렬 인덕터 (사이 절점에 다른 부품 없음, 1 Ω 대신 바로 접지)", finalize!(network))
end
let network = Network(); n = nodes(network, 3)
    add_component!(network, "V", DCVoltageSource(1.0), n[1], 0)
    add_component!(network, "L1", SeriesInductor(1e-3, 0.0, 0.0, 0.0), n[1], n[2])
    add_component!(network, "L2", SeriesInductor(2e-3, 0.0, 0.0, 0.0), n[2], n[3])
    add_component!(network, "R", Resistor(1.0), n[3], 0)
    try_run("(다) 명세 그대로: 1 V - L - m - L - 1 Ω", finalize!(network))
end
let network = Network(); n = nodes(network, 1)
    add_component!(network, "I", DCCurrentSource(1e-3), n[1], 0)
    add_component!(network, "L", SeriesInductor(1e-3, 0.0, 0.0, 0.0), n[1], 0)
    try_run("(라) 전류원 - 인덕터", finalize!(network))
end
let network = Network(); n = nodes(network, 2)
    add_component!(network, "V", DCVoltageSource(1.0), n[1], 0)
    add_component!(network, "R", Resistor(1.0), n[1], n[2])
    add_component!(network, "D", IdealDiode(), n[2], 0)
    add_component!(network, "C", SeriesCapacitor(1e-6, 0.0, 0.0, 0.0), n[2], 0)
    try_run("(마) 이상 다이오드 ‖ 커패시터", finalize!(network))
end

println("(3) 테스트 6 지수: 5 V - 1 kΩ - 전류 센서 - 지수 다이오드 (I_S 1e-12, N 1.8)")
let network = Network(); n = nodes(network, 3)
    add_component!(network, "V", DCVoltageSource(5.0), n[1], 0)
    add_component!(network, "R", Resistor(1e3), n[1], n[2])
    add_component!(network, "A", CurrentSensor(), n[2], n[3])
    add_component!(network, "D", ExponentialDiode(1e-12, THERMAL_VOLTAGE_25C; emission_coefficient=1.8), n[3], 0)
    add_component!(network, "Vd", VoltageSensor(), n[3], 0)
    finalize!(network)
    prepare_start_probe!(1e-3)
    result = simulate(single(network), methods[2][2]; t_end=1e-3, n_steps=10)
    i = result.outputs["net"][1, end]
    v = result.outputs["net"][2, end]
    @printf("  전류 %.12e A, 다이오드 식과 차 %.2e A, 저항 식 (5 − v)/1k와 차 %.2e A\n", i,
        abs(1e-12 * (exp(v / (1.8 * THERMAL_VOLTAGE_25C)) - 1) - i), abs((5 - v) / 1e3 - i))
end

println("(4) 테스트 12 분해 횟수와 할당")
let network = Network(); n = nodes(network, 3)
    add_component!(network, "V", DCVoltageSource(2.5), n[1], 0)
    add_component!(network, "R", Resistor(1e3), n[1], n[2])
    add_component!(network, "A", CurrentSensor(), n[2], n[3])
    add_component!(network, "C", SeriesCapacitor(2.2e-6, 47.0, 1e-4, 0.3), n[3], 0)
    add_component!(network, "Vm", VoltageSensor(), n[3], 0)
    finalize!(network)
    FACTORIZATION_COUNT[] = 0
    prepare_start_probe!(10e-3)
    simulate(single(network), methods[2][2]; t_end=10e-3, n_steps=100)
    println("  E1 BDF 1e-8 분해 횟수 ", FACTORIZATION_COUNT[])
end
const C21_OMEGA = 2pi * 0.15e6
function c21(diode)
    network = Network()
    n = [add_node!(network, Electrical, name) for name in ["s", "a", "b", "A", "c"]]
    add_component!(network, "u0", VoltageSource(t -> -sin(C21_OMEGA * t)), n[1], 0)
    add_component!(network, "R1", Resistor(1e3), n[1], n[2])
    add_component!(network, "L", Inductor(25.3e-6), n[2], n[3])
    add_component!(network, "iL", CurrentSensor(), n[3], n[4])
    add_component!(network, "R2", Resistor(20.0), n[4], n[5])
    add_component!(network, "C", Capacitor(100e-9), n[5], 0)
    add_component!(network, "uC", VoltageSensor(), n[5], 0)
    add_component!(network, "D", diode, n[4], 0)
    return finalize!(network)
end
let
    FACTORIZATION_COUNT[] = 0
    prepare_start_probe!(500e-6)
    result, _ = NuriSystem.simulate_events(single(c21(IdealDiode())), methods[1][2]; t_end=500e-6, n_steps=100)
    println("  C21 이상 DOPRI5 1e-8 분해 횟수 ", FACTORIZATION_COUNT[], ", 사건 ", length(result.events), ", 한계 2 × 사건 + 4 = ", 2 * length(result.events) + 4)
    block = FastNetworkBlock(c21(PiecewiseLinearDiode(0.01, 5.0, 1e-6)))
    mode = NuriSystem.simulation_internal_state(block)
    x = [1e-3, 0.01]; u = Float64[]; dx = zeros(2); y = zeros(2); g = zeros(1)
    NuriSystem.refresh_mode!(mode, block, x, u, 0.0)
    for k in 1:3
        NuriSystem.simulation_derivatives!(dx, block, x, u, 1e-9 * k, mode, nothing)
        NuriSystem.simulation_output!(y, block, x, u, 2e-9 * k, mode, nothing)
        NuriSystem.event_values!(g, block, x, u, 3e-9 * k, mode)
    end
    a1 = @allocated NuriSystem.simulation_derivatives!(dx, block, x, u, 1e-6, mode, nothing)
    a2 = @allocated NuriSystem.simulation_output!(y, block, x, u, 2e-6, mode, nothing)
    a3 = @allocated NuriSystem.event_values!(g, block, x, u, 3e-6, mode)
    n = 100000
    elapsed = @elapsed for k in 1:n
        NuriSystem.simulation_derivatives!(dx, block, x, u, 1e-9 * k, mode, nothing)
    end
    @printf("  C21 구간 선형 할당: 우변 %d, 출력 %d, 감시 %d byte. 우변 한 번 %.3f µs\n", a1, a2, a3, elapsed / n * 1e6)
end
