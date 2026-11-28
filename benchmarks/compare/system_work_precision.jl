# 블록 시스템 경로(simulate, BDF)의 시간과 정확도를 재고 Simulink/Simscape와 이전 측정에 비교한다.
# 사용: julia --project=. benchmarks/compare/system_work_precision.jl <label> <output.csv> [max_grid_nodes] [baseline.csv] [minimum_sample_s]
#   label             CSV의 variant 열 값 (예: main, task013)
#   max_grid_nodes    이 수보다 큰 열 격자는 재지 않는다 (기본 10000)
#   baseline.csv      같은 허용 오차의 시간 비 (이번 측정 ÷ 기준 측정)를 출력할 이전 측정. "-"이면 없음
#   minimum_sample_s  한 번의 측정이 이보다 짧으면 같은 풀이를 묶어 잰다 [s] (기본 0.02)
# 이 스크립트는 오류를 던지지 않는다. 기준을 넘어도 끝까지 실행하고 결과를 출력한다.

using NuriSystem
using NuriODE
using Printf

include(joinpath(@__DIR__, "work_precision.jl"))
include(joinpath(dirname(@__DIR__), "system_speed_models.jl"))

const SIMSCAPE_CSV = joinpath(dirname(@__DIR__), "data", "simscape_013.csv")

function read_csv_rows(path)
    lines = readlines(path)
    header = split(lines[1], ',')
    rows = Dict{String, String}[]
    for line in lines[2:end]
        if isempty(strip(line))
            continue
        end
        row = Dict{String, String}()
        for (key, value) in zip(header, split(line, ','))
            row[String(key)] = String(value)
        end
        push!(rows, row)
    end
    return rows
end

# 한 번의 측정이 minimum_sample_s보다 짧으면 같은 풀이를 여러 번 묶어 재고 횟수로 나눈다.
# 수십~수백 µs 풀이는 한 번씩 재면 운영체제 잡음이 시간의 수십 %가 되기 때문이다
# (docs/problems/013-block-speed.md 2.2). 묶음 시간도 work_precision.jl과 같은 규칙으로 고른다:
# 한 번 실행한 뒤 묶음 10개를 재고 양 끝을 버린 8개의 중앙값 [s].
const DEFAULT_MINIMUM_SAMPLE_S = 0.02

function measure_batched(solve, minimum_sample_s)
    result = solve()
    single_s = @elapsed solve()
    repeats = max(1, ceil(Int, minimum_sample_s / single_s))
    function solve_batch()
        for repeat in 1:repeats
            solve()
        end
        return nothing
    end
    batch_result, batch_s = measure_work_precision(solve_batch)
    return result, batch_s / repeats
end

function measure_models(label, output_csv, max_grid_nodes, minimum_sample_s)
    rows = Any[]
    open(output_csv, "w") do file
        println(file, "model,size,variant,tolerance,build_s,run_s,scd")
        for model in system_speed_models()
            if model.model == "heat_grid" && model.size > max_grid_nodes
                continue
            end
            build_s = @elapsed (system = model.build())
            for tolerance in SYSTEM_SPEED_TOLERANCES
                method = BDF(; relative_tolerance=tolerance, absolute_tolerance=tolerance)
                solve = () -> simulate(system, method; t_end=model.t_end_s, n_steps=1)
                result, run_s = measure_batched(solve, minimum_sample_s)
                scd = model.scd(result)
                @printf(file, "%s,%d,%s,%.0e,%.6f,%.7f,%.4f\n", model.model, model.size, label, tolerance, build_s, run_s, scd)
                @printf("%-10s %6d tol=%.0e build=%.4f s run=%.6f s scd=%.3f\n", model.model, model.size, tolerance, build_s, run_s, scd)
                flush(file)
                flush(stdout)
                push!(rows, (model=model.model, size=model.size, tolerance=tolerance, run_s=run_s, scd=scd))
            end
        end
    end
    return rows
end

function same_model(row, model, model_size)
    return row["model"] == model && parse(Int, row["size"]) == model_size
end

# Simscape 행 중 실제 결과가 있는 행 (limit_* 행과 scd가 없는 행은 뺀다).
function simscape_points(simscape_rows, model, model_size)
    points = NamedTuple{(:tolerance, :scd, :time_s), Tuple{Float64, Float64, Float64}}[]
    for row in simscape_rows
        if !same_model(row, model, model_size)
            continue
        end
        if startswith(row["solver"], "limit")
            continue
        end
        scd = parse(Float64, row["scd"])
        if isfinite(scd)
            push!(points, (tolerance=parse(Float64, row["tolerance"]), scd=scd, time_s=parse(Float64, row["execution_s"])))
        end
    end
    return points
end

# 다른 점보다 느리면서 덜 정확한 점은 뺀다. 남은 점은 Simulink 두 풀이기의 가장 좋은 선택이다.
function pareto_front(points)
    front = eltype(points)[]
    for point in points
        dominated = false
        for other in points
            if other != point && other.scd >= point.scd && other.time_s <= point.time_s
                dominated = true
            end
        end
        if !dominated
            push!(front, point)
        end
    end
    return front
end

function model_keys(rows)
    found_keys = Tuple{String, Int}[]
    for row in rows
        key = (row.model, row.size)
        if !in(key, found_keys)
            push!(found_keys, key)
        end
    end
    return found_keys
end

# 같은 허용 오차의 정확도: scd(Nuri) − max(scd(daessc), scd(ode15s)).
function print_accuracy_table(rows, simscape_rows)
    println("System speed 같은 허용 오차의 정확도 (Nuri − Simulink 두 풀이기 중 더 정확한 값)")
    @printf("%-10s %6s %6s %8s %8s\n", "model", "size", "count", "mean", "worst")
    all_differences = Float64[]
    for (model, model_size) in model_keys(rows)
        references = simscape_points(simscape_rows, model, model_size)
        differences = Float64[]
        for row in rows
            if row.model != model || row.size != model_size
                continue
            end
            best_scd = -Inf
            for reference in references
                if isapprox(reference.tolerance, row.tolerance; rtol=1e-9)
                    best_scd = max(best_scd, reference.scd)
                end
            end
            if isfinite(best_scd)
                push!(differences, row.scd - best_scd)
            end
        end
        append!(all_differences, differences)
        if isempty(differences)
            @printf("%-10s %6d %6d %8s %8s\n", model, model_size, 0, "-", "-")
        else
            @printf("%-10s %6d %6d %+8.3f %+8.3f\n", model, model_size, length(differences),
                sum(differences) / length(differences), minimum(differences))
        end
    end
    @printf("%-10s %6s %6d %+8.3f %+8.3f\n", "all", "", length(all_differences),
        sum(all_differences) / length(all_differences), minimum(all_differences))
    return nothing
end

# 같은 정확도의 시간 비: Nuri 시간 ÷ Simulink 순수 실행 시간 (Pareto 전선의 각 점에서 보간).
function print_simulink_ratio_table(rows, simscape_rows)
    println("System speed 같은 정확도의 시간 비 (Nuri ÷ Simulink 실행 시간)")
    @printf("%-10s %6s %6s %10s %10s\n", "model", "size", "count", "median", "maximum")
    for (model, model_size) in model_keys(rows)
        references = pareto_front(simscape_points(simscape_rows, model, model_size))
        points = Tuple{Float64, Float64}[]
        for row in rows
            if row.model == model && row.size == model_size
                push!(points, (row.scd, row.run_s))
            end
        end
        statistics = ratio_statistics(equal_accuracy_ratios(points, references))
        @printf("%-10s %6d %6d %10.4f %10.4f\n", model, model_size, statistics.count, statistics.median, statistics.maximum)
    end
    return nothing
end

# 같은 허용 오차의 시간 비: 이번 측정 ÷ 기준 측정.
function print_baseline_ratio_table(rows, baseline_rows)
    println("System speed 같은 허용 오차의 시간 비 (이번 측정 ÷ 기준 측정)")
    @printf("%-10s %6s %6s %10s %10s\n", "model", "size", "count", "median", "maximum")
    for (model, model_size) in model_keys(rows)
        ratios = Float64[]
        for row in rows
            if row.model != model || row.size != model_size
                continue
            end
            for baseline in baseline_rows
                if !same_model(baseline, model, model_size)
                    continue
                end
                if isapprox(parse(Float64, baseline["tolerance"]), row.tolerance; rtol=1e-9)
                    push!(ratios, row.run_s / parse(Float64, baseline["run_s"]))
                end
            end
        end
        statistics = ratio_statistics(sort!(ratios))
        @printf("%-10s %6d %6d %10.4f %10.4f\n", model, model_size, statistics.count, statistics.median, statistics.maximum)
    end
    return nothing
end

function main(arguments)
    label = arguments[1]
    output_csv = arguments[2]
    max_grid_nodes = 10000
    if length(arguments) >= 3
        max_grid_nodes = parse(Int, arguments[3])
    end
    minimum_sample_s = DEFAULT_MINIMUM_SAMPLE_S
    if length(arguments) >= 5
        minimum_sample_s = parse(Float64, arguments[5])
    end
    rows = measure_models(label, output_csv, max_grid_nodes, minimum_sample_s)
    simscape_rows = read_csv_rows(SIMSCAPE_CSV)
    print_accuracy_table(rows, simscape_rows)
    print_simulink_ratio_table(rows, simscape_rows)
    baseline_csv = "-"
    if length(arguments) >= 4
        baseline_csv = arguments[4]
    end
    if baseline_csv != "-"
        print_baseline_ratio_table(rows, read_csv_rows(baseline_csv))
    end
    return nothing
end

if abspath(PROGRAM_FILE) == @__FILE__
    main(ARGS)
end
