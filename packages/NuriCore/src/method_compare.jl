# 같은 자리에 끼우는 두 방법을 같은 문제로 풀어 정확도와 시간을 견준다.
# 문제와 정답은 솔버 패키지가 등록한다. 새 방법의 폴더에서는 바꿀 수 없다.

function median(values)
    ordered = sort(values)
    middle = (length(ordered) + 1) / 2
    return (ordered[floor(Int, middle)] + ordered[ceil(Int, middle)]) / 2
end

"""
    ComparisonProblem(name, slot, case, text, source, sizes, smooth, solve)

비교 문제 하나.

- `case`: 케이스의 종류 (예: `"flow3d.external"`). 방법의 `cases`에 없으면 "범위 밖"이다. 빈 글이면 모든 방법이 푼다.
- `sizes`: 격자의 칸 수. 작은 것부터 적는다. `smooth`: 정답이 매끄러워서 수렴 차수를 검사할 수 있는지.
- `solve(part, size)`: 풀고 `(spacing, error, values, memory_bytes)`를 돌려준다. `values`는 더 보일 값 (이름 → 수)이다.
"""
struct ComparisonProblem
    name::String
    slot::String
    case::String
    text::String
    source::String
    sizes::Vector{Int}
    smooth::Bool
    solve::Any
end

const COMPARISON_PROBLEMS = Dict{String, ComparisonProblem}()

"""
    register_comparison_problem!(problem)

비교 문제를 등록한다.
"""
function register_comparison_problem!(problem::ComparisonProblem)
    COMPARISON_PROBLEMS[problem.name] = problem
    return nothing
end

"""
    comparison_problems(slot) -> Vector{ComparisonProblem}

그 자리의 비교 문제를 이름 순서로 돌려준다.
"""
comparison_problems(slot::AbstractString) = [COMPARISON_PROBLEMS[name] for name in sort!(collect(keys(COMPARISON_PROBLEMS))) if COMPARISON_PROBLEMS[name].slot == slot]

"""
    MethodScore

방법 하나가 문제 하나에서 얻은 값. `state`는 `:ok`, `:failed`, `:out_of_range` 가운데 하나다.
`seconds[회차, 격자]`는 풀이 시간이다. `order`는 가장 가는 두 격자의 관측 차수다.
"""
struct MethodScore
    method::String
    problem::String
    state::Symbol
    message::String
    sizes::Vector{Int}
    errors::Vector{Float64}
    order::Float64
    seconds::Matrix{Float64}
    values::Vector{Pair{String, Float64}}
    memory_bytes::Int
end

"""
    MethodCheck(method, name, passed, message)

자동 검사 하나의 결과: 폴더의 시험, 수렴, 논문의 수.
"""
struct MethodCheck
    method::String
    name::String
    passed::Bool
    message::String
end

"""
    ComparisonResult

두 방법의 비교 결과. `time_ratios`: 문제 → 같은 정확도에서 `method`의 시간 ÷ `baseline`의 시간 (맞출 정확도가 없으면 `nothing`).
"""
struct ComparisonResult
    slot::String
    method::String
    baseline::String
    fingerprints::Dict{String, String}
    scores::Vector{MethodScore}
    time_ratios::Dict{String, Union{Nothing, Float64}}
    checks::Vector{MethodCheck}
end

is_passed(result::ComparisonResult) = all(check -> check.passed, result.checks) && all(score -> score.method != result.method || score.state != :failed, result.scores)

# 시간 재기: docs/timing-method.md의 3회차 번갈아 재기. 한 번이 0.3 s보다 짧으면 7번 재서 앞의 2번을 버리고 5번을 평균한다
# (0.1 s보다 짧으면 0.1 s가 되도록 묶는다). 더 긴 풀이는 첫 풀이로 준비를 마쳤으므로 회차마다 한 번 잰다.
const COMPARE_ROUNDS = 3
const REPEAT_LIMIT_S = 0.3
const SHORTEST_SAMPLE_S = 0.1
const LONG_SOLVE_S = 5.0

function solve_seconds(solve, part, size, first_seconds)
    if first_seconds >= REPEAT_LIMIT_S
        return @elapsed solve(part, size)
    end
    bundle = max(1, ceil(Int, SHORTEST_SAMPLE_S / first_seconds))
    samples = map(1:7) do _
        @elapsed for _ in 1:bundle
            solve(part, size)
        end
    end
    return sum(samples[3:end]) / 5 / bundle
end

failed_score(method, problem, state, message) =
    MethodScore(method, problem.name, state, message, Int[], Float64[], NaN, zeros(0, 0), Pair{String, Float64}[], 0)

# 격자마다 한 번씩 풀어 오차를 얻는다. 실패하면 이유를 적는다.
function first_solves(problem, method, part)
    try
        return map(problem.sizes) do size
            first_seconds = @elapsed answer = problem.solve(part, size)
            if !isfinite(answer.error)
                throw(ErrorException("$(size)칸 격자에서 답이 발산했습니다"))
            end
            # 첫 풀이에는 번역 시간이 섞이므로, 짧은 풀이는 한 번 더 풀어 얼마나 되풀이할지 정한다.
            return merge(answer, (seconds=first_seconds < LONG_SOLVE_S ? @elapsed(problem.solve(part, size)) : first_seconds,))
        end
    catch exception
        if exception isa InterruptException
            rethrow()
        end
        state = exception isa OutOfRangeError ? :out_of_range : :failed
        return failed_score(method, problem, state, first(sprint(showerror, exception), 500))
    end
end

"""
    compare_problem(problem, entries) -> Vector{MethodScore}

문제 하나를 방법마다 풀고, 푼 방법들의 시간을 번갈아 잰다. `entries`는 `(이름, 값, 풀 수 있는 케이스)`의 목록이다.
"""
function compare_problem(problem::ComparisonProblem, entries)
    outcomes = map(entries) do (name, part, cases)
        if cases !== nothing && !isempty(problem.case) && problem.case ∉ cases
            return failed_score(name, problem, :out_of_range, "$(problem.case) 케이스를 풀지 않는 방법입니다")
        end
        return first_solves(problem, name, part)
    end
    seconds = [zeros(COMPARE_ROUNDS, length(problem.sizes)) for _ in entries]
    for round in 1:COMPARE_ROUNDS, (column, size) in enumerate(problem.sizes)
        order = isodd(round) ? eachindex(entries) : reverse(eachindex(entries))
        for index in order
            if !isa(outcomes[index], MethodScore)
                seconds[index][round, column] = solve_seconds(problem.solve, entries[index][2], size, outcomes[index][column].seconds)
            end
        end
    end
    return map(eachindex(entries)) do index
        answers = outcomes[index]
        if answers isa MethodScore
            return answers
        end
        errors = [Float64(answer.error) for answer in answers]
        order = length(errors) > 1 && all(>(0), errors) ? observed_order([answer.spacing for answer in answers[end-1:end]], errors[end-1:end])[1] : NaN
        return MethodScore(entries[index][1], problem.name, :ok, "", problem.sizes, errors, order, seconds[index],
                           [String(name) => Float64(value) for (name, value) in answers[end].values], answers[end].memory_bytes)
    end
end

# 정확도에 대한 log(시간)의 선형 보간. 잰 범위 밖이면 nothing이다.
function seconds_at(errors, seconds, wanted)
    order = sortperm(errors)
    x, y = log.(errors[order]), log.(seconds[order])
    position = searchsortedlast(x, log(wanted))
    if position == length(x) && x[end] == log(wanted)
        return exp(y[end])
    elseif position < 1 || position >= length(x)
        return nothing
    end
    weight = (log(wanted) - x[position]) / (x[position + 1] - x[position])
    return exp((1 - weight) * y[position] + weight * y[position + 1])
end

"""
    same_accuracy_ratio(score, baseline) -> Float64 또는 nothing

같은 정확도를 얻는 데 걸린 시간의 비 (방법 ÷ 기준). 두 방법이 잰 오차마다 회차별 비를 구하고, 회차의 중앙값을 낸 다음 점들의 중앙값을 낸다.
두 방법의 오차 범위가 겹치지 않으면 `nothing`이다.
"""
function same_accuracy_ratio(score::MethodScore, baseline::MethodScore)
    if score.state != :ok || baseline.state != :ok || !all(>(0), score.errors) || !all(>(0), baseline.errors)
        return nothing
    end
    ratios = Float64[]
    for wanted in unique!(sort!([score.errors; baseline.errors]))
        pairs = [(seconds_at(score.errors, score.seconds[round, :], wanted), seconds_at(baseline.errors, baseline.seconds[round, :], wanted)) for round in 1:COMPARE_ROUNDS]
        if all(pair -> pair[1] !== nothing && pair[2] !== nothing, pairs)
            push!(ratios, median([pair[1] / pair[2] for pair in pairs]))
        end
    end
    return isempty(ratios) ? nothing : median(ratios)
end

# ---- 자동 검사 ----

function folder_test_check(folder::SolverFolder)
    path = joinpath(folder.path, "test.jl")
    if !isfile(path)
        return MethodCheck(folder.name, "folder_test", false, "test.jl이 없습니다")
    end
    try
        Base.include(Module(Symbol("Test_", folder.name)), path)
        return MethodCheck(folder.name, "folder_test", true, "test.jl 통과")
    catch exception
        return MethodCheck(folder.name, "folder_test", false, first(sprint(showerror, exception), 500))
    end
end

# 매끄러운 문제에서 격자를 줄이면 오차가 적어도 1차로 줄어야 한다.
function convergence_check(score::MethodScore)
    passed = issorted(score.errors; rev=true) && score.order >= 1
    return MethodCheck(score.method, "convergence.$(score.problem)", passed, "관측 차수 $(round(score.order; digits=2)) (1 이상이어야 함)")
end

function paper_check(folder::SolverFolder, check::PaperCheck, scores)
    name = "paper.$(check.problem).$(check.quantity)"
    position = findfirst(score -> score.method == folder.name && score.problem == check.problem && score.state == :ok, scores)
    if position === nothing
        return MethodCheck(folder.name, name, false, "그 문제의 답이 없습니다")
    end
    score = scores[position]
    values = Dict{String, Float64}(score.values)
    values["order"] = score.order
    values["error"] = score.errors[end]
    if !haskey(values, check.quantity)
        return MethodCheck(folder.name, name, false, "그런 값이 없습니다. 있는 값: $(join(sort!(collect(keys(values))), ", "))")
    end
    found = values[check.quantity]
    return MethodCheck(folder.name, name, abs(found - check.value) <= check.tolerance,
                       "$(round(found; sigdigits=4)) (논문 $(check.value) ± $(check.tolerance), $(check.source))")
end

"""
    compare_methods(slot, method; baseline="", problems=String[], project_folder=pwd()) -> ComparisonResult

`method`를 `baseline` (비우면 그 자리의 기준 방법)과 견준다. `problems`를 비우면 그 자리의 모든 문제를 푼다.
폴더의 코드를 이 프로세스에서 돌리므로, 다른 프로그램 안에서는 따로 켠 프로세스에서 부른다.
"""
function compare_methods(slot_name::AbstractString, method::AbstractString; baseline::AbstractString="", problems=String[], project_folder::AbstractString=pwd())
    slot = method_slot(slot_name)
    base = isempty(baseline) ? slot.baseline : baseline
    if method == base
        throw(ArgumentError("cannot compare $(repr(method)) with itself; choose another baseline"))
    end
    available = comparison_problems(slot.name)
    unknown = setdiff(problems, [problem.name for problem in available])
    if !isempty(unknown)
        throw(ArgumentError("unknown comparison problem $(join(unknown, ", ")); available: $(join([problem.name for problem in available], ", "))"))
    end
    chosen = isempty(problems) ? available : filter(problem -> problem.name in problems, available)
    folders = SolverFolder[]
    entries = map([method, base]) do name
        part = load_method!(slot.name, name; project_folder=project_folder)
        if haskey(slot.builtin, name)
            return (name, part, nothing)
        end
        folder = find_solver_folder(name; project_folder=project_folder)
        push!(folders, folder)
        return (name, part, folder.cases)
    end
    checks = [folder_test_check(folder) for folder in folders if folder.name == method]
    scores = MethodScore[]
    ratios = Dict{String, Union{Nothing, Float64}}()
    for problem in chosen
        # 방금 읽은 방법의 함수가 보이게 한다.
        pair = Base.invokelatest(compare_problem, problem, entries)
        append!(scores, pair)
        ratios[problem.name] = same_accuracy_ratio(pair[1], pair[2])
        if problem.smooth && pair[1].state == :ok
            push!(checks, convergence_check(pair[1]))
        end
        println("비교 문제 $(problem.name) 끝")
        flush(stdout)
    end
    for folder in folders, check in folder.checks
        if folder.name == method && any(problem -> problem.name == check.problem, chosen)
            push!(checks, paper_check(folder, check, scores))
        end
    end
    return ComparisonResult(slot.name, method, base, Dict(folder.name => folder.fingerprint for folder in folders), scores, ratios, checks)
end

# ---- 케이스와 요약 ----

function run_comparison_case(case)
    table = get(case.params, "compare", nothing)
    if !isa(table, AbstractDict) || !haskey(table, "slot") || !haskey(table, "method")
        throw(ArgumentError("method_compare needs a [compare] table with slot and method"))
    end
    return compare_methods(table["slot"], table["method"]; baseline=get(table, "baseline", ""), problems=get(table, "problems", String[]))
end

shown_number(value) = isnan(value) ? "-" : string(round(value; sigdigits=3))

"""
    comparison_summary(result) -> String

비교 결과를 표 (Markdown)로 만든다.
"""
function comparison_summary(result::ComparisonResult)
    lines = ["비교: $(result.slot) 자리, $(result.method) (새 방법)와 $(result.baseline) (기준)", "",
             "| 문제 | 방법 | 상태 | 격자별 오차 | 차수 | 격자별 시간 (s) | 자료의 크기 (MB) | 그 밖의 값 |", "|---|---|---|---|---|---|---|---|"]
    for score in result.scores
        if score.state != :ok
            push!(lines, "| $(score.problem) | $(score.method) | $(score.state == :failed ? "실패" : "범위 밖") | $(score.message) | | | | |")
            continue
        end
        errors = join(["$(size): $(shown_number(value))" for (size, value) in zip(score.sizes, score.errors)], ", ")
        seconds = join([shown_number(median(score.seconds[:, column])) for column in eachindex(score.sizes)], ", ")
        values = join(["$(name) $(shown_number(value))" for (name, value) in score.values], ", ")
        push!(lines, "| $(score.problem) | $(score.method) | 품 | $(errors) | $(shown_number(score.order)) | $(seconds) | $(shown_number(score.memory_bytes / 1e6)) | $(values) |")
    end
    push!(lines, "", "같은 정확도를 얻는 시간 ($(result.method) ÷ $(result.baseline), 1보다 작으면 새 방법이 빠름)")
    for name in sort!(collect(keys(result.time_ratios)))
        ratio = result.time_ratios[name]
        push!(lines, "- $(name): $(ratio === nothing ? "비교할 수 없음 (오차 범위가 겹치지 않거나 풀지 못함)" : shown_number(ratio))")
    end
    push!(lines, "", "새 방법의 자동 검사")
    append!(lines, ["- $(check.passed ? "통과" : "실패") $(check.name): $(check.message)" for check in result.checks])
    return join(lines, "\n")
end

register_solver!("method_compare", run_comparison_case; summary=comparison_summary)
