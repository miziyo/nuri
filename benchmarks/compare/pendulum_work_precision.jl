# C21 줄 진자의 사건 시각 정확도와 풀이 시간을 잰다.
# 사용: julia --project=. benchmarks/compare/pendulum_work_precision.jl <결과.csv>

using Printf
using NuriSystem: simulate
using NuriODE: DormandPrince, BDF, NDF

include(joinpath(@__DIR__, "..", "rope_pendulum_fixtures.jl"))
using .RopePendulumFixtures

function solve_pendulum_once(method)
    return simulate(pendulum_system(), method; t_end=8.0, n_steps=100)
end

function time_pendulum_solve_s(method)
    # 0.1 s 이상씩 일곱 묶음을 재고 처음 두 묶음은 버린다.
    samples_s = zeros(7)
    for i in eachindex(samples_s)
        started_ns = time_ns()
        elapsed_ns = zero(started_ns)
        repeats = 0
        while elapsed_ns < 100_000_000
            solve_pendulum_once(method)
            repeats += 1
            elapsed_ns = time_ns() - started_ns
        end
        samples_s[i] = (elapsed_ns / repeats) * 1e-9
    end
    return sum(view(samples_s, 3:7)) / 5
end

function pendulum_work_precision(output_path)
    reference_times_s = pendulum_reference_times_s(read_pendulum_events(), 8.0)
    methods = (("dopri5", DormandPrince), ("bdf", BDF), ("ndf", NDF))
    open(output_path, "w") do io
        println(io, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for (solver, method_type) in methods, grid_index in 4:2:32
            rtol = 10.0^(-(3 + grid_index / 4))
            atol = 1e-3 * rtol
            method = method_type(; relative_tolerance=rtol, absolute_tolerance=atol)
            result = solve_pendulum_once(method)
            measured_times_s = pendulum_measured_times_s(result)
            # F, S와 꼭대기 다섯 시각의 최대 절대 오차를 −log₁₀으로 바꾼다.
            scd = NaN
            if length(measured_times_s) == length(reference_times_s)
                scd = -log10(maximum(abs.(measured_times_s .- reference_times_s)))
            end
            elapsed_s = time_pendulum_solve_s(method)
            # 공개 simulate 경로에서 수집하지 않는 통계는 시제품과 같이 0을 쓴다.
            @printf(io, "pendulum,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n", solver, rtol, atol, scd, elapsed_s)
        end
    end
    return nothing
end

if length(ARGS) != 1
    throw(ArgumentError("usage: pendulum_work_precision.jl <output.csv>"))
end
pendulum_work_precision(only(ARGS))
