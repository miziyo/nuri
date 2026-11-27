# 시제품 017b: Simscape(benchmarks/matlab/simscape_electrical.m)와 같은 문제·허용 오차·기록 시각으로
# FastNetworkBlock(network_block_fast.jl)을 NuriSystem.simulate로 풀고 시간을 잰다 (docs/timing-method.md 3절의 한 번 측정).
# 사용: julia --project=. prototypes/017-electrical-diode/electrical_work_precision_proto.jl 결과.csv
# CSV: problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s

using Printf
import NuriSystem
using NuriSystem: BlockSystem, add_block!, simulate
using NuriODE: DormandPrince, BDF, NDF
include(joinpath(@__DIR__, "network_block_fast.jl"))

const C21_OMEGA = 2pi * 0.15e6
const THERMAL_VOLTAGE_25C = 1.380649e-23 * 298.15 / 1.602176634e-19
const DATA = joinpath(@__DIR__, "..", "..", "benchmarks", "data")
const RECORD_COUNT = 101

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

function read_rows(file)
    lines = readlines(joinpath(DATA, file))
    return [parse.(Float64, split(line, ",")) for line in lines[2:end]]
end

const PROBLEMS = [
    (name="c21_pwl", build=() -> c21_network(PiecewiseLinearDiode(0.01, 5.0, 1e-6)), reference="electrical_c21_pwl_reference.csv", columns=[2, 3], t_end=500e-6),
    (name="c21_shockley", build=() -> c21_network(ExponentialDiode(1e-8, 26e-3)), reference="electrical_c21_shockley_full_reference.csv", columns=[2, 3], t_end=500e-6),
    (name="rectifier", build=rectifier_network, reference="electrical_rectifier_reference.csv", columns=[2], t_end=40e-3),
]

const METHODS = [("dopri5", (r, a) -> DormandPrince(; relative_tolerance=r, absolute_tolerance=a)),
                 ("bdf", (r, a) -> BDF(; relative_tolerance=r, absolute_tolerance=a)),
                 ("ndf", (r, a) -> NDF(; relative_tolerance=r, absolute_tolerance=a))]

function solve_once(problem, method)
    system = BlockSystem()
    add_block!(system, "net", FastNetworkBlock(problem.build()))
    prepare_start_probe!(problem.t_end)
    return simulate(system, method; t_end=problem.t_end, n_steps=RECORD_COUNT - 1)
end

function scd_of(result, problem, reference)
    stride = (length(reference) - 1) ÷ (RECORD_COUNT - 1)
    worst = 0.0
    for (row, column) in enumerate(problem.columns)
        scale = maximum(abs(r[column]) for r in reference)
        error = maximum(abs(result.outputs["net"][row, k] - reference[1 + (k - 1) * stride][column]) for k in 1:RECORD_COUNT)
        worst = max(worst, error / scale)
    end
    return -log10(worst)
end

# 7번 재고 처음 2번을 버린 평균. 한 번이 0.1 s보다 짧으면 0.1 s 이상이 되도록 묶는다.
function timed(problem, method)
    single_s = @elapsed solve_once(problem, method)
    repeats = max(1, ceil(Int, 0.1 / single_s))
    run_s = Float64[]
    for run in 1:7
        push!(run_s, @elapsed(for k in 1:repeats
            solve_once(problem, method)
        end) / repeats)
    end
    return sum(run_s[3:7]) / 5
end

function main(output_file)
    open(output_file, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for problem in PROBLEMS
            reference = read_rows(problem.reference)
            for (solver, make) in METHODS
                for m in 4:2:32
                    rtol = 10.0^(-(3 + m / 4))
                    atol = rtol * 1e-3
                    method = make(rtol, atol)
                    result = solve_once(problem, method)
                    scd = scd_of(result, problem, reference)
                    time_s = timed(problem, method)
                    @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", problem.name, solver, rtol, atol, scd, time_s)
                    @printf("%s %s %.1e scd %.2f %.4f s\n", problem.name, solver, rtol, scd, time_s)
                end
            end
        end
    end
end

main(ARGS[1])
