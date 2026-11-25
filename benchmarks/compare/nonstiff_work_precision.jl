# 비강성 문제의 작업량과 정밀도를 CSV에 쓰고 ode45와 시간 비를 비교한다.

using NuriODE: DormandPrince, solve_ode

include("work_precision.jl")
include(joinpath(@__DIR__, "..", "nonstiff_problems.jl"))

function measure_nonstiff(solve)
    # 첫 풀이로 컴파일을 끝내고 이 풀이의 결과를 정확도와 통계에 사용한다.
    solution = solve()
    minimum_batch_s = 0.1
    single_s = @elapsed solve()
    repeats = max(1, ceil(Int, minimum_batch_s / single_s))
    batch_times_s = zeros(7)
    while true
        for batch in eachindex(batch_times_s)
            batch_times_s[batch] = @elapsed for repetition in 1:repeats
                solve()
            end
        end
        # 한 풀이의 추정 시간보다 빨라진 경우에도 각 묶음이 0.1 s 이상이어야 한다.
        shortest_s = minimum(batch_times_s)
        if shortest_s >= minimum_batch_s
            break
        end
        # 짧았던 묶음의 속도로 횟수를 다시 추정하고 작은 측정 흔들림에 여유를 둔다.
        repeats = ceil(Int, 1.05 * repeats * minimum_batch_s / shortest_s)
    end
    # 준비 묶음 두 개를 빼고 다섯 묶음의 평균을 풀이 한 번의 시간 [s]으로 환산한다.
    elapsed_s = sum(view(batch_times_s, 3:7)) / 5 / repeats
    return solution, elapsed_s
end

function read_nonstiff_ode45()
    path = joinpath(@__DIR__, "..", "data", "ode45_nonstiff.csv")
    reference_type = @NamedTuple{scd::Float64, time_s::Float64}
    references = Dict{String, Vector{reference_type}}()
    for line in Iterators.drop(eachline(path), 1)
        columns = split(line, ',')
        scd = parse(Float64, columns[5])
        time_s = parse(Float64, columns[9])
        points = get!(references, columns[1]) do
            return reference_type[]
        end
        push!(points, (scd=scd, time_s=time_s))
    end
    return references
end

function write_nonstiff_rows(file, benchmark)
    points = Tuple{Float64, Float64}[]
    for tolerance in nonstiff_tolerances()
        method = DormandPrince(; relative_tolerance=tolerance, absolute_tolerance=tolerance)
        solution, elapsed_s = measure_nonstiff(() -> solve_ode(benchmark.problem, method))
        final_state = view(solution.x, :, size(solution.x, 2))
        scd = benchmark.accuracy(final_state)
        statistics = solution.statistics
        @printf(file, "%s,dopri5,%.6e,%.6e,%.4f,%d,%d,%d,%.6e\n",
            benchmark.name, tolerance, tolerance, scd, statistics.steps, statistics.failed_steps,
            statistics.rhs_evaluations, elapsed_s)
        push!(points, (scd, elapsed_s))
    end
    return points
end

function compare_nonstiff(output_path)
    references = read_nonstiff_ode45()
    println("DOPRI5 같은 정확도의 시간 비 (Nuri / ode45)")
    @printf("%-12s %6s %10s %10s\n", "problem", "points", "median", "maximum")
    open(output_path, "w") do file
        println(file, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for benchmark in nonstiff_problems()
            points = write_nonstiff_rows(file, benchmark)
            # 공통 보간은 두 풀이기에서 관측한 scd의 겹치는 범위만 사용한다.
            ratios = equal_accuracy_ratios(points, references[benchmark.name])
            statistics = ratio_statistics(ratios)
            @printf("%-12s %6d %10.4f %10.4f\n", benchmark.name,
                statistics.count, statistics.median, statistics.maximum)
        end
    end
    println("DOPRI5 작업량-정밀도 CSV 저장: ", normpath(output_path))
    return nothing
end

if length(ARGS) != 1
    throw(ArgumentError("usage: nonstiff_work_precision.jl <output.csv>"))
end
compare_nonstiff(only(ARGS))
