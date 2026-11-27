# 019 B1은 닫힌 해 오차와 종속 수를 검사하고, 단독 실행은 B2 시간도 잰다.
module DependentStatesBenchmark

using NuriODE: DormandPrince, BDF, NDF
using NuriSystem: simulate
using Printf
using Test

include("dependent_state_fixtures.jl")
using .DependentStateFixtures: dependent_case, traced_network, dependent_count

const METHODS = (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
const TOLERANCES = (1e-6, 1e-8, 1e-10)
const RECORD_STEPS = 100

# 기준값은 019 배경의 RC·RL·RLC 계단 응답과 교류 전압원의 사인파다.
# 허용 오차는 019 B1의 표 그대로이며, 시제품의 끝 상태 상대 오차 약 3배다.
const FIRST_ORDER_LIMITS = ((2.3e-7, 2.6e-9, 3e-11), (3e-6, 8.2e-8, 2.1e-9), (2.8e-6, 7.6e-8, 2.1e-9))
const CASES = (
    (kind=Val(:rc), name="RC", dependents=1, limits=FIRST_ORDER_LIMITS),
    (kind=Val(:rl), name="RL", dependents=1, limits=FIRST_ORDER_LIMITS),
    (kind=Val(:rlc), name="RLC", dependents=2,
        limits=((6.2e-7, 8.1e-9, 8.5e-11), (4.3e-6, 1.6e-7, 4.1e-9), (4.5e-6, 1.4e-7, 4e-9))),
    (kind=Val(:ac), name="AC", dependents=1,
        limits=((9.4e-7, 9e-9, 2.2e-10), (3.3e-5, 4.5e-7, 9.9e-9), (7.2e-6, 4.8e-7, 1.5e-8))),
)

function solver(method, rtol)
    return method(; relative_tolerance=rtol, absolute_tolerance=1e-3 * rtol)
end

function check_accuracy(problem)
    network, t_end, exact = dependent_case(problem.kind)
    system, trace = traced_network(network)
    reference = exact(t_end)
    for (method_index, (label, method)) in enumerate(METHODS)
        for (tolerance_index, rtol) in enumerate(TOLERANCES)
            result = simulate(system, solver(method, rtol); t_end, n_steps=RECORD_STEPS)
            states = result.outputs["circuit"]
            relative_error = maximum(abs.(states[:, end] - reference)) / maximum(abs, reference)
            dependents = dependent_count(trace)
            @printf("DEPENDENT %s %s rtol=%.0e relative=%.3e dependents=%d\n",
                problem.name, label, rtol, relative_error, dependents)
            @test relative_error <= problem.limits[method_index][tolerance_index]
            @test dependents == problem.dependents
        end
    end
    return nothing
end

function simulation_time_s(system, method, t_end, repetitions)
    elapsed_s = @elapsed for repetition in 1:repetitions
        simulate(system, method; t_end, n_steps=RECORD_STEPS)
    end
    return elapsed_s / repetitions
end

function paired_timing_s(reduced, single, method, t_end)
    simulation_time_s(reduced, method, t_end, 1)
    simulation_time_s(single, method, t_end, 1)
    reduced_s = simulation_time_s(reduced, method, t_end, 1)
    single_s = simulation_time_s(single, method, t_end, 1)
    # 빠른 회로도 한 묶음이 약 0.1 s가 되게 반복하고 순서를 교대한다.
    repetitions = max(1, ceil(Int, 0.1 / min(reduced_s, single_s)))
    reduced_samples = Float64[]
    single_samples = Float64[]
    ratios = Float64[]
    for sample in 1:7
        if isodd(sample)
            reduced_s = simulation_time_s(reduced, method, t_end, repetitions)
            single_s = simulation_time_s(single, method, t_end, repetitions)
        else
            single_s = simulation_time_s(single, method, t_end, repetitions)
            reduced_s = simulation_time_s(reduced, method, t_end, repetitions)
        end
        if sample > 2
            push!(reduced_samples, reduced_s)
            push!(single_samples, single_s)
            push!(ratios, reduced_s / single_s)
        end
    end
    return sort!(reduced_samples)[3], sort!(single_samples)[3], sort!(ratios)[3]
end

function report_timings()
    for problem in CASES[1:3]
        network, t_end, _ = dependent_case(problem.kind)
        reduced, _ = traced_network(network)
        network, _, _ = dependent_case(problem.kind; single=true)
        single, _ = traced_network(network)
        for (label, method) in METHODS, rtol in TOLERANCES
            reduced_s, single_s, ratio = paired_timing_s(reduced, single, solver(method, rtol), t_end)
            @printf("B2 %s %s rtol=%.0e reduced_us=%.2f single_us=%.2f ratio=%.3f\n",
                problem.name, label, rtol, 1e6 * reduced_s, 1e6 * single_s, ratio)
        end
    end
    return nothing
end

@testset "019 종속 상태 B1" begin
    for problem in CASES
        @testset "$(problem.name)" begin
            check_accuracy(problem)
        end
    end
end

if abspath(PROGRAM_FILE) == @__FILE__
    report_timings()
end

end
