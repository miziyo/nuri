# 큰 강성 문제의 작업량과 정밀도를 기록하고 같은 scd에서 실행 시간을 비교한다.

using Printf: @printf

include(joinpath(@__DIR__, "..", "large_stiff_problems.jl"))

function median_of_sorted(values)
    count = length(values)
    middle = (count + 1) ÷ 2
    if iseven(count)
        return (values[middle] + values[middle + 1]) / 2
    end
    return values[middle]
end

function measure_large_benchmark(entry, method)
    # 한 번 실행해 컴파일한 뒤 같은 풀이를 열 번 재고 양 끝을 버린다.
    state, stats = solve_large_benchmark(entry, method)
    elapsed_s = Vector{Float64}(undef, 10)
    for i in eachindex(elapsed_s)
        elapsed_s[i] = @elapsed solve_large_benchmark(entry, method)
    end
    sort!(elapsed_s)
    return state, stats, median_of_sorted(view(elapsed_s, 2:9))
end

function write_large_benchmark_rows(file, entry)
    points = Tuple{Float64, Float64}[]
    for grid_index in entry.grid
        method = large_bdf_method(entry, grid_index)
        rtol = method.relative_tolerance
        atol = method.absolute_tolerance
        state, stats, elapsed_s = measure_large_benchmark(entry, method)
        scd, mescd = large_benchmark_accuracy(entry, state, rtol, atol)
        @printf(file, "%s,%d,nuri_bdf,%.6e,%.6e,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%.6e\n",
            entry.name, entry.size, rtol, atol, scd, mescd, stats.steps, stats.failed_steps,
            stats.rhs_evaluations, stats.jacobian_evaluations, stats.lu_factorizations,
            stats.linear_solves, elapsed_s)
        push!(points, (scd, elapsed_s))
    end
    return points
end

function equal_accuracy_ratios(points, references)
    sort!(points; by=first)
    accuracies = first.(points)
    ratios = Float64[]
    for reference in references
        scd = reference.scd
        if scd < first(accuracies) || scd > last(accuracies)
            continue
        end
        right = searchsortedfirst(accuracies, scd)
        if accuracies[right] == scd
            elapsed_s = points[right][2]
        else
            left = right - 1
            fraction = (scd - accuracies[left]) / (accuracies[right] - accuracies[left])
            log_left_s = log(points[left][2])
            log_right_s = log(points[right][2])
            elapsed_s = exp(log_left_s + fraction * (log_right_s - log_left_s))
        end
        push!(ratios, elapsed_s / reference.time_s)
    end
    return sort!(ratios)
end

function print_equal_accuracy_table(results)
    println("BDF large 같은 정확도의 시간 비 (Nuri / ode15s)")
    @printf("%-10s %8s %8s %10s %10s\n", "problem", "size", "count", "median", "maximum")
    for result in results
        ratios = result.ratios
        median_ratio = isempty(ratios) ? NaN : median_of_sorted(ratios)
        maximum_ratio = isempty(ratios) ? NaN : last(ratios)
        @printf("%-10s %8d %8d %10.4f %10.4f\n", result.name, result.size,
            length(ratios), median_ratio, maximum_ratio)
    end
    return nothing
end

function compare_large_benchmarks()
    references = read_large_matlab_reference()
    output_path = joinpath(@__DIR__, "..", "data", "nuri_bdf_large_problems.csv")
    results = open(output_path, "w") do file
        println(file, "problem,size,variant,rtol,atol,scd,mescd,nsteps,nfailed,nfevals,npds,ndecomps,nsolves,time_s")
        return map(large_stiff_benchmarks(; heat_last_grid_index=10)) do entry
            points = write_large_benchmark_rows(file, entry)
            matching = filter(row -> row.name == entry.name && row.size == entry.size, references)
            ratios = equal_accuracy_ratios(points, matching)
            return (name=entry.name, size=entry.size, ratios=ratios)
        end
    end
    print_equal_accuracy_table(results)
    println("BDF large 작업량-정밀도 CSV 저장: ", normpath(output_path))
    return nothing
end

compare_large_benchmarks()
