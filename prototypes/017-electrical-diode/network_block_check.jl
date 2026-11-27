# 시제품 017b: NetworkBlock(network_block.jl)을 NuriSystem.simulate로 푼다.
#   (1) C21 네 다이오드 모델과 정류기: 자체 기준해와 오차, 걸음, 시간 (판정 한계의 근거)
#   (2) t = 0에서 감시 함수가 정확히 0이고 올라가는 경우 (0 규칙 켬/끔)
#   (3) 동시 전환 (같은 다이오드 2개 직렬 = 2배 다이오드 1개)
#   (4) 직접 전달: 센서 → 적분기 → 제어 원천, 센서 → 이득 → 제어 원천 (대수 루프)
# 사용 (저장소 최상위): julia --project=. prototypes/017-electrical-diode/network_block_check.jl

using Printf
import NuriSystem
using NuriSystem: BlockSystem, add_block!, connect!, simulate, Constant, Gain, Integrator
using NuriODE: DormandPrince, BDF, NDF
include(joinpath(@__DIR__, "network_block.jl"))

function sim_events(system, method; t_end, n_steps)
    prepare_start_probe!(t_end)
    return NuriSystem.simulate_events(system, method; t_end, n_steps)
end

function sim(system, method; t_end, n_steps)
    prepare_start_probe!(t_end)
    return simulate(system, method; t_end, n_steps)
end

const C21_OMEGA = 2pi * 0.15e6
const THERMAL_VOLTAGE_25C = 1.380649e-23 * 298.15 / 1.602176634e-19

# 출력 1 = 인덕터 전류 [A] (전류 센서), 출력 2 = 커패시터 전압 [V] (전압 센서)
function c21_network(diode)
    network = Network()
    names = ["source", "between R1 and L", "between L and sensor", "A", "between R2 and C"]
    nodes = [add_node!(network, Electrical, name) for name in names]
    add_component!(network, "u0", VoltageSource(t -> -sin(C21_OMEGA * t)), nodes[1], 0)
    add_component!(network, "R1", Resistor(1e3), nodes[1], nodes[2])
    add_component!(network, "L", Inductor(25.3e-6), nodes[2], nodes[3])
    add_component!(network, "iL", CurrentSensor(), nodes[3], nodes[4])
    add_component!(network, "R2", Resistor(20.0), nodes[4], nodes[5])
    add_component!(network, "C", Capacitor(100e-9), nodes[5], 0)
    add_component!(network, "uC", VoltageSensor(), nodes[5], 0)
    add_component!(network, "D", diode, nodes[4], 0)
    return finalize!(network)
end

function rectifier_network()
    network = Network()
    a = add_node!(network, Electrical, "source")
    b = add_node!(network, Electrical, "out")
    add_component!(network, "V", VoltageSource(t -> 5 * sin(2pi * 50 * t)), a, 0)
    add_component!(network, "D", ExponentialDiode(1e-12, THERMAL_VOLTAGE_25C; emission_coefficient=1.8), a, b)
    add_component!(network, "R", Resistor(1e3), b, 0)
    add_component!(network, "C", Capacitor(10e-6), b, 0)
    add_component!(network, "uC", VoltageSensor(), b, 0)
    return finalize!(network)
end

function single_network_system(network)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function read_rows(file)
    lines = readlines(file)
    return [parse.(Float64, split(line, ",")) for line in lines[2:end]]
end

# 출력 성분마다 (최대 절대 오차 / 기준 최대 크기)의 최댓값. 첫 행(t = 0)도 비교한다.
function relative_error(outputs, reference, columns)
    worst = 0.0
    for (row, column) in enumerate(columns)
        scale = maximum(abs(r[column]) for r in reference)
        error = maximum(abs(outputs[row, k] - reference[k][column]) for k in eachindex(reference))
        worst = max(worst, error / scale)
    end
    return worst
end

methods = [("DOPRI5", tol -> DormandPrince(; relative_tolerance=tol, absolute_tolerance=tol * 1e-3)),
           ("BDF", tol -> BDF(; relative_tolerance=tol, absolute_tolerance=tol * 1e-3)),
           ("NDF", tol -> NDF(; relative_tolerance=tol, absolute_tolerance=tol * 1e-3))]

function run_case(system, method, t_end, n_steps)
    if any(block -> NuriSystem.n_events(block) > 0, system.blocks)
        result, statistics = sim_events(system, method; t_end, n_steps)
        return result, statistics.steps, length(result.events)
    end
    return sim(system, method; t_end, n_steps), -1, 0
end

function compare(label, build, reference, columns, t_end)
    n_steps = length(reference) - 1
    println(label, "  (기록 ", n_steps + 1, "개)")
    for tolerance in [1e-6, 1e-8, 1e-10]
        for (name, make) in methods
            run_case(single_network_system(build()), make(tolerance), t_end, n_steps)
            system = single_network_system(build())
            SOLVE_COUNT[] = 0
            elapsed_s = @elapsed result, steps, n_events = run_case(system, make(tolerance), t_end, n_steps)
            error = relative_error(result.outputs["net"], reference, columns)
            @printf("  %-6s %.0e: 상대 오차 %.2e  걸음 %6d  사건 %3d  대수 풀이 %7d  %.4f s\n",
                name, tolerance, error, steps, n_events, SOLVE_COUNT[], elapsed_s)
        end
    end
end

results = joinpath(@__DIR__, "results")
if !("skip1" in ARGS)
    println("(1) 기준해 비교 (NuriSystem.simulate, 밀집 기록)")
    compare("C21 이상", () -> c21_network(IdealDiode()), read_rows(joinpath(results, "c21_diode_ideal_samples.csv")), [2, 3], 500e-6)
    compare("C21 구간 선형", () -> c21_network(PiecewiseLinearDiode(0.01, 5.0, 1e-6)), read_rows(joinpath(results, "c21_diode_pwl_samples.csv")), [2, 3], 500e-6)
    compare("C21 Shockley 전체", () -> c21_network(ExponentialDiode(1e-8, 26e-3)), read_rows(joinpath(results, "c21_diode_shockley_full_samples.csv")), [2, 3], 500e-6)
    compare("C21 Shockley 차단형", () -> c21_network(ExponentialDiode(1e-8, 26e-3; reverse_cutoff=true)), read_rows(joinpath(results, "c21_diode_shockley_cutoff_samples.csv")), [2, 3], 500e-6)
    compare("정류기 (uC)", rectifier_network, read_rows(joinpath(results, "rectifier_reference.csv")), [2], 40e-3)
end

println("(2) t = 0에서 감시 함수가 정확히 0이고 올라감")
# (2a) 사인 원천 sin(2π 1 kHz t) - 100 Ω - 이상 다이오드 - 접지, 다이오드와 병렬 아닌 직렬 인덕터 (상태 하나).
#      다이오드는 t = 0에서 전압 0, 곧 순방향. 기댓값: 반주기 동안 켜짐 (전류 > 0).
function sine_diode_network()
    network = Network()
    n = [add_node!(network, Electrical, "n$k") for k in 1:4]
    add_component!(network, "V", VoltageSource(t -> sin(2pi * 1e3 * t)), n[1], 0)
    add_component!(network, "R", Resistor(100.0), n[1], n[2])
    add_component!(network, "L", Inductor(1e-3), n[2], n[3])
    add_component!(network, "A", CurrentSensor(), n[3], n[4])
    add_component!(network, "R2", Resistor(1e6), n[4], 0)
    add_component!(network, "D", IdealDiode(), n[4], 0)
    return finalize!(network)
end
# (2b) 제어 전압원(입력 = 램프 1000 t V) - 1 kΩ - 이상 다이오드, 전류 센서. 상태 없음. 기댓값 i = t A.
function ramp_diode_system()
    network = Network()
    n = [add_node!(network, Electrical, "n$k") for k in 1:3]
    add_component!(network, "V", ControlledVoltageSource(), n[1], 0)
    add_component!(network, "R", Resistor(1e3), n[1], n[2])
    add_component!(network, "A", CurrentSensor(), n[2], n[3])
    add_component!(network, "D", IdealDiode(), n[3], 0)
    finalize!(network)
    system = BlockSystem()
    add_block!(system, "rate", Constant(1000.0))
    add_block!(system, "ramp", Integrator(0.0))
    add_block!(system, "net", NetworkBlock(network))
    connect!(system, ("rate", 1), ("ramp", 1))
    connect!(system, ("ramp", 1), ("net", 1))
    return system
end
for rule in [true, false]
    USE_START_PROBE[] = rule
    for (name, make) in methods
        try
            result, statistics = sim_events(single_network_system(sine_diode_network()), make(1e-8); t_end=1e-3, n_steps=100)
            current = result.outputs["net"][1, :]
            first_time = isempty(result.events) ? NaN : result.events[1].time_s
            result_b, _ = sim_events(ramp_diode_system(), make(1e-8); t_end=1e-3, n_steps=100)
            ramp_error = maximum(abs.(result_b.outputs["net"][1, :] .- result_b.t))
            @printf("  시작 탐침 %-5s %-6s (2a) 첫 사건 %.3e s, 사건 %d, 최대 전류 %.3e A | (2b) 사건 %d, i − t 최대 %.2e A\n",
                string(rule), name, first_time, length(result.events), maximum(current), length(result_b.events), ramp_error)
        catch err
            println("  시작 탐침 $rule $name: ", first(sprint(showerror, err), 200))
        end
    end
end
USE_START_PROBE[] = true

println("(3) 동시 전환: 같은 다이오드 2개 직렬 = 2배 다이오드 1개 (V_f 0.3 V, R_on 1 Ω, G_off 1 µS)")
function series_network(diodes)
    network = Network()
    n = [add_node!(network, Electrical, "n$k") for k in 1:(1 + length(diodes))]
    add_component!(network, "V", VoltageSource(t -> 5 * sin(2pi * 1e3 * t)), n[1], 0)
    add_component!(network, "R", Resistor(100.0), n[1], n[2])
    for (k, d) in enumerate(diodes)
        last_node = k == length(diodes) ? 0 : n[2 + k]
        add_component!(network, "D$k", d, n[1 + k], last_node)
    end
    add_component!(network, "L", Inductor(10e-3), n[2], 0)
    add_component!(network, "A", VoltageSensor(), n[2], 0)
    return finalize!(network)
end
for (name, make) in methods
    two, _ = sim_events(single_network_system(series_network([PiecewiseLinearDiode(0.3, 1.0, 1e-6), PiecewiseLinearDiode(0.3, 1.0, 1e-6)])), make(1e-10); t_end=3e-3, n_steps=300)
    one, _ = sim_events(single_network_system(series_network([PiecewiseLinearDiode(0.6, 2.0, 0.5e-6)])), make(1e-10); t_end=3e-3, n_steps=300)
    a = two.outputs["net"][1, :]
    b = one.outputs["net"][1, :]
    @printf("  %-6s 전압 최대 차이 / 최대 %.2e, 사건 수 2개 직렬 %d, 1개 %d\n", name, maximum(abs.(a .- b)) / maximum(abs.(b)), length(two.events), length(one.events))
end

println("(4) 직접 전달")
# (4a) 전압 센서(커패시터 전압) → 적분기 → 제어 전압원. RC: R 1 kΩ, C 1 µF.
#      v_s = ∫ v_C dt, C dv_C/dt = (v_s − v_C)/R. 처음 v_C = 1 V. 해석해는 2차 선형계.
# (4b) 전류 센서 → 이득 −500 → 제어 전압원 (대수 루프): v_s = −500 i, i = (v_s − v_C)/R → i = −v_C/(R + 500).
function feedback_system(kind)
    network = Network()
    n = [add_node!(network, Electrical, "n$k") for k in 1:3]
    add_component!(network, "V", ControlledVoltageSource(), n[1], 0)
    add_component!(network, "A", CurrentSensor(), n[1], n[2])
    add_component!(network, "R", Resistor(1e3), n[2], n[3])
    add_component!(network, "C", Capacitor(1e-6, 1.0), n[3], 0)
    add_component!(network, "Vm", VoltageSensor(), n[3], 0)
    finalize!(network)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    if kind == :integrator
        add_block!(system, "int", Integrator(0.0))
        connect!(system, ("net", 2), ("int", 1))
        connect!(system, ("int", 1), ("net", 1))
    else
        add_block!(system, "gain", Gain(-500.0))
        connect!(system, ("net", 1), ("gain", 1))
        connect!(system, ("gain", 1), ("net", 1))
    end
    return system
end
for (name, make) in methods
    for kind in [:integrator, :gain]
        try
            result = sim(feedback_system(kind), make(1e-10); t_end=5e-3, n_steps=100)
            vC = result.outputs["net"][2, :]
            if kind == :gain
                exact = exp.(-result.t ./ (1.5e3 * 1e-6))
            else
                # x = [v_C, w], w = ∫ v_C: dv_C/dt = (w − v_C)/(RC), dw/dt = v_C
                tau = 1e-3
                A = [-1/tau 1/tau; 1.0 0.0]
                exact = [(exp(A * t) * [1.0, 0.0])[1] for t in result.t]
            end
            @printf("  %-6s %-10s v_C 최대 오차 %.2e V\n", name, string(kind), maximum(abs.(vC .- exact)))
        catch err
            println("  $name $kind: ", first(sprint(showerror, err), 200))
        end
    end
end
