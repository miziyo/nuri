# 022 T2: RC 격자 BDF와 013 Simscape 열 격자를 같은 정확도에서 비교한다.
# 사용: julia --project=. benchmarks/compare/sparse_network_work_precision.jl
module SparseNetworkWorkPrecision

include("system_work_precision.jl")
include(joinpath(dirname(@__DIR__), "sparse_network_fixtures.jl"))
using .SparseNetworkFixtures

function sparse_network_work_precision()
    simscape = read_csv_rows(SIMSCAPE_CSV)
    results = NamedTuple[]
    println("SPARSE_NETWORK T2 BDF 측정")
    for n in (10, 20, 30, 50, 70)
        system = rc_grid_system(n)
        points = Tuple{Float64, Float64}[]
        for tolerance in SYSTEM_SPEED_TOLERANCES
            method = BDF(; relative_tolerance=tolerance, absolute_tolerance=tolerance)
            solve = () -> simulate(system, method; t_end=0.1, n_steps=1)
            result, elapsed_s = measure_batched(solve, DEFAULT_MINIMUM_SAMPLE_S)
            scd = rc_grid_scd(result, n)
            push!(points, (scd, elapsed_s))
            @printf("SPARSE_NETWORK T2 n=%d r=0 rtol=%.0e scd=%.4f run_s=%.7f\n",
                n, tolerance, scd, elapsed_s)
            flush(stdout)
        end
        reference = pareto_front(simscape_points(simscape, "heat_grid", n^2))
        ratios = equal_accuracy_ratios(points, reference)
        push!(results, (n=n, statistics=ratio_statistics(ratios)))
    end
    println("SPARSE_NETWORK T2 같은 정확도의 시간 비 (RC 격자 ÷ Simscape)")
    @printf("%6s %8s %10s %10s %8s\n", "n", "count", "median", "maximum", "pass")
    for result in results
        stats = result.statistics
        # 70×70은 Simscape가 013에서 풀지 못해(limit_error) 비교 점이 없다. 보고만 한다 (문제 기록 022 1.8).
        if stats.count == 0
            verdict = "report"
        else
            verdict = string(stats.median <= 1.0)
        end
        @printf("%6d %8d %10.4f %10.4f %8s\n", result.n, stats.count, stats.median,
            stats.maximum, verdict)
    end
    return nothing
end

sparse_network_work_precision()

end
