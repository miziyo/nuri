# 큰 강성 문제의 작업량과 정밀도를 기록하고 같은 scd에서 실행 시간을 비교한다.

include("work_precision.jl")
include(joinpath(@__DIR__, "..", "large_stiff_problems.jl"))

function write_large_benchmark_rows(file, entry, method_type, variant)
    points = Tuple{Float64, Float64}[]
    for grid_index in entry.grid
        method = large_bdf_method(method_type, entry, grid_index)
        rtol = method.relative_tolerance
        atol = method.absolute_tolerance
        result, elapsed_s = measure_work_precision(() -> solve_large_benchmark(entry, method))
        state, stats = result
        scd, mescd = large_benchmark_accuracy(entry, state, rtol, atol)
        @printf(file, "%s,%d,%s,%.6e,%.6e,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%.6e\n",
            entry.name, entry.size, variant, rtol, atol, scd, mescd, stats.steps, stats.failed_steps,
            stats.rhs_evaluations, stats.jacobian_evaluations, stats.lu_factorizations,
            stats.linear_solves, elapsed_s)
        push!(points, (scd, elapsed_s))
    end
    return points
end

function compare_large_benchmarks()
    references = read_large_matlab_reference()
    output_path = joinpath(@__DIR__, "..", "data", "nuri_bdf_large_problems.csv")
    results = open(output_path, "w") do file
        println(file, "problem,size,variant,rtol,atol,scd,mescd,nsteps,nfailed,nfevals,npds,ndecomps,nsolves,time_s")
        return map(large_stiff_benchmarks(; heat_last_grid_index=10)) do entry
            bdf = write_large_benchmark_rows(file, entry, BDF, "nuri_bdf")
            ndf = write_large_benchmark_rows(file, entry, NDF, "nuri_ndf")
            matlab = filter(row -> row.name == entry.name && row.size == entry.size, references)
            return compare_work_precision(entry.name, entry.size, bdf, ndf, matlab)
        end
    end
    print_work_precision_tables("BDF large", results)
    println("BDF large 작업량-정밀도 CSV 저장: ", normpath(output_path))
    return nothing
end

compare_large_benchmarks()
