# 정확도가 같은 지점에서 실행 시간을 비교하는 두 스크립트의 공통 계산이다.

using Printf: @printf

function median_of_sorted(values)
    count = length(values)
    middle = (count + 1) ÷ 2
    if iseven(count)
        return (values[middle] + values[middle + 1]) / 2
    end
    return values[middle]
end

function measure_work_precision(solve)
    # 한 번의 예비 풀이 후 열 번 재고 양 끝을 버린 나머지의 중앙값을 구한다.
    result = solve()
    elapsed_s = Vector{Float64}(undef, 10)
    for i in eachindex(elapsed_s)
        elapsed_s[i] = @elapsed solve()
    end
    sort!(elapsed_s)
    return result, median_of_sorted(view(elapsed_s, 2:9))
end

function equal_accuracy_ratios(points, references)
    ordered_points = sort(points; by=first)
    accuracies = first.(ordered_points)
    ratios = Float64[]
    for reference in references
        scd = reference.scd
        if scd < first(accuracies) || scd > last(accuracies)
            continue
        end
        right = searchsortedfirst(accuracies, scd)
        if accuracies[right] == scd
            elapsed_s = ordered_points[right][2]
        else
            # scd에 대해 log(시간)을 선형 보간한다. 관측 범위 밖은 비교하지 않는다.
            left = right - 1
            fraction = (scd - accuracies[left]) / (accuracies[right] - accuracies[left])
            log_left_s = log(ordered_points[left][2])
            log_right_s = log(ordered_points[right][2])
            elapsed_s = exp(log_left_s + fraction * (log_right_s - log_left_s))
        end
        push!(ratios, elapsed_s / reference.time_s)
    end
    return sort!(ratios)
end

function ratio_statistics(ratios)
    if isempty(ratios)
        return (count=0, median=NaN, maximum=NaN)
    end
    return (count=length(ratios), median=median_of_sorted(ratios), maximum=last(ratios))
end

function compare_work_precision(name, size, bdf_points, ndf_points, matlab)
    bdf_references = [(scd=scd, time_s=time_s) for (scd, time_s) in bdf_points]
    return (name=name, size=size,
        bdf_vs_matlab=ratio_statistics(equal_accuracy_ratios(bdf_points, matlab)),
        ndf_vs_matlab=ratio_statistics(equal_accuracy_ratios(ndf_points, matlab)),
        ndf_vs_bdf=ratio_statistics(equal_accuracy_ratios(ndf_points, bdf_references)))
end

function print_work_precision_tables(label, results)
    println(label, " 같은 정확도의 시간 비 (Nuri / ode15s NDF)")
    @printf("%-10s %6s %8s %10s %10s %8s %10s %10s\n", "problem", "size",
        "BDF n", "BDF median", "BDF max", "NDF n", "NDF median", "NDF max")
    for result in results
        bdf = result.bdf_vs_matlab
        ndf = result.ndf_vs_matlab
        @printf("%-10s %6d %8d %10.4f %10.4f %8d %10.4f %10.4f\n",
            result.name, result.size, bdf.count, bdf.median, bdf.maximum,
            ndf.count, ndf.median, ndf.maximum)
    end

    println(label, " 같은 정확도의 시간 비 (NDF / BDF)")
    @printf("%-10s %6s %8s %10s %10s\n", "problem", "size", "count", "median", "maximum")
    for result in results
        stats = result.ndf_vs_bdf
        @printf("%-10s %6d %8d %10.4f %10.4f\n",
            result.name, result.size, stats.count, stats.median, stats.maximum)
    end
    faster_count = count(result -> result.ndf_vs_bdf.median < 1, results)
    largest_median = maximum(result -> result.ndf_vs_bdf.median, results)
    println("NDF가 빠른 문제 수 / 전체: ", faster_count, " / ", length(results))
    @printf("중앙값의 최댓값: %.4f\n", largest_median)
    return nothing
end
