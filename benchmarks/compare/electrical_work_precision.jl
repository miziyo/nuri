# Simscape와 같은 회로·허용 오차·기록 시각에서 NuriSystem 풀이의 정확도와 시간을 잰다.
# 사용: julia --project=. benchmarks/compare/electrical_work_precision.jl <결과.csv>

using Printf
using NuriNetwork
using NuriSystem: simulate

include(joinpath(@__DIR__, "..", "electrical_network_fixtures.jl"))
using .ElectricalNetworkFixtures

const DATA = joinpath(@__DIR__, "..", "data")
const RECORD_COUNT = 101
const PROBLEMS = (
    (name="c21_pwl", build=() -> c21_network(PiecewiseLinearDiode(;
        forward_voltage_V=0.01, on_resistance_Ohm=5, off_conductance_S=1e-6)),
        reference="electrical_c21_pwl_reference.csv", columns=(2, 3), t_end=500e-6),
    (name="c21_shockley", build=() -> c21_network(c21_shockley()),
        reference="electrical_c21_shockley_full_reference.csv", columns=(2, 3), t_end=500e-6),
    (name="rectifier", build=rectifier_network,
        reference="electrical_rectifier_reference.csv", columns=(2,), t_end=40e-3),
)

function solve_once(problem, method)
    system = circuit_system(problem.build())
    return simulate(system, method; problem.t_end, n_steps=RECORD_COUNT - 1)
end

# 한 묶음을 0.1 s 이상 실행하고, 7회 중 처음 2회를 버린다 (시간 측정 방법 3절).
function timed_solve(problem, method)
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            solve_once(problem, method)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = (elapsed_ns / repeats) * 1e-9
    end
    return sum(view(samples_s, 3:7)) / 5
end

function electrical_work_precision(output_path)
    open(output_path, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for problem in PROBLEMS
            reference = read_electrical_columns(joinpath(DATA, problem.reference), problem.columns)
            stride = (size(reference, 2) - 1) ÷ (RECORD_COUNT - 1)
            # 오차는 기록 시각에 해당하는 행에서 재고, 크기는 기준해 전체의 최댓값을 쓴다.
            sampled = reference[:, 1:stride:end]
            scales = maximum(abs, reference; dims=2)
            for (solver, method_type) in ELECTRICAL_METHODS, grid_index in 4:2:32
                rtol = 10.0^(-(3 + grid_index / 4))
                atol = 1e-3 * rtol
                method = electrical_method(method_type, rtol)
                result = solve_once(problem, method)
                scd = -log10(electrical_relative_error(result.outputs["circuit"], sampled; scales))
                elapsed_s = timed_solve(problem, method)
                # 시제품과 Simscape CSV처럼 공개 simulate 경로에서 수집하지 않는 통계는 0으로 둔다.
                @printf(io, "%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", problem.name, solver, rtol, atol, scd, elapsed_s)
                @printf("%s %s %.1e scd %.2f %.4f s\n", problem.name, solver, rtol, scd, elapsed_s)
            end
        end
    end
    return nothing
end

if length(ARGS) != 1
    throw(ArgumentError("usage: electrical_work_precision.jl <output.csv>"))
end
electrical_work_precision(only(ARGS))
