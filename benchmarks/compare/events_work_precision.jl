# NuriODE 이벤트 풀이를 측정하고 같은 정확도의 MATLAB 풀이 시간과 비교한다.

using NuriODE: solve_events

include("work_precision.jl")
include(joinpath(@__DIR__, "..", "c21_problems.jl"))

function measure_c21(solve)
    # 첫 풀이에서 JIT 컴파일을 끝낸다.
    result = solve()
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
        # 추정 때보다 실행이 빨라졌으면 모든 묶음이 0.1 s 이상이 되도록 다시 잰다.
        shortest_s = minimum(batch_times_s)
        if shortest_s >= minimum_batch_s
            break
        end
        repeats = ceil(Int, 1.05 * repeats * minimum_batch_s / shortest_s)
    end
    # 처음 두 묶음을 제외한 평균을 풀이 한 번의 시간 [s]으로 환산한다.
    elapsed_s = sum(view(batch_times_s, 3:7)) / 5 / repeats
    return result, elapsed_s
end

function read_c21_timing(filename)
    path = joinpath(@__DIR__, "..", "data", filename)
    references = Dict{Tuple{String, String}, Vector{@NamedTuple{scd::Float64, time_s::Float64}}}()
    for line in Iterators.drop(eachline(path), 1)
        columns = split(line, ',')
        scd = parse(Float64, columns[5])
        if isfinite(scd)
            points = get!(references, (columns[1], columns[2])) do
                return @NamedTuple{scd::Float64, time_s::Float64}[]
            end
            push!(points, (scd=scd, time_s=parse(Float64, columns[9])))
        end
    end
    return references
end

function c21_ode_measurement(name, method, reference)
    if name == "bounce_drag"
        resting = Ref(false)
        problem = c21_bounce_problem(; resting)
        function solve_bounce()
            resting[] = false
            return solve_events(problem, method)
        end
        solution, elapsed_s = measure_c21(solve_bounce)
        error_s = c21_bounce_error(c21_bounce_times(solution), reference.drag_times_s)
        return -log10(error_s), solution.statistics, elapsed_s
    end

    heights_m = [10.0]
    depressions_m = Float64[]
    in_contact = Ref(false)
    problem = c21_contact_problem(heights_m, depressions_m; in_contact)
    function solve_contact()
        # 매 풀이를 같은 초기 모드와 빈 극값 기록으로 시작한다.
        resize!(heights_m, 1)
        empty!(depressions_m)
        in_contact[] = false
        return solve_events(problem, method)
    end
    solution, elapsed_s = measure_c21(solve_contact)
    error = c21_contact_error(heights_m, depressions_m, reference)
    return -log10(error), solution.statistics, elapsed_s
end

function c21_work_precision(output_path, measure, reference_file, label)
    reference = c21_reference_data()
    timing = read_c21_timing(reference_file)
    println("$label 같은 정확도의 시간 비")
    @printf("%-12s %-16s %6s %10s %10s\n", "problem", "pair", "points", "median", "maximum")
    open(output_path, "w") do file
        println(file, "problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s")
        for problem in ("bounce_drag", "contact")
            absolute_ratio = problem == "contact" ? 1e-3 : 1.0
            for (solver, constructor, matlab_solver) in (("dopri5", DormandPrince, "ode45"),
                    ("bdf", BDF, "ode15s"), ("ndf", NDF, "ode15s"))
                points = Tuple{Float64, Float64}[]
                for rtol in c21_tolerances()
                    atol = absolute_ratio * rtol
                    method = constructor(; relative_tolerance=rtol, absolute_tolerance=atol)
                    scd, statistics, elapsed_s = measure(problem, method, reference)
                    @printf(file, "%s,%s,%.6e,%.6e,%.4f,%d,%d,%d,%.6e\n",
                        problem, solver, rtol, atol, scd, statistics.steps, statistics.failed_steps,
                        statistics.rhs_evaluations, elapsed_s)
                    if isfinite(scd)
                        push!(points, (scd, elapsed_s))
                    end
                end
                reference_points = get(timing, (problem, matlab_solver), ())
                ratios = isempty(points) ? Float64[] : equal_accuracy_ratios(points, reference_points)
                statistics = ratio_statistics(ratios)
                @printf("%-12s %-16s %6d %10.4f %10.4f\n", problem, "$solver/$matlab_solver",
                    statistics.count, statistics.median, statistics.maximum)
            end
        end
    end
    println("작업량-정밀도 CSV 저장 ", normpath(output_path))
    return nothing
end

if abspath(PROGRAM_FILE) == @__FILE__
    if length(ARGS) != 1
        throw(ArgumentError("usage: events_work_precision.jl <output.csv>"))
    end
    c21_work_precision(only(ARGS), c21_ode_measurement, "c21_matlab_events.csv", "NuriODE ÷ MATLAB")
end
