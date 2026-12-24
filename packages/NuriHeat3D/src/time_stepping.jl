# 비정상 해석의 시간 간격을 정하고, 간격을 두 배로 했을 때 온도가 얼마나 바뀌는지 잰다.

# 자동일 때 처음 견주는 단계의 수. 남기는 시각의 수이기도 하다.
const SAVED_TIME_COUNT = 50
const LARGEST_AUTOMATIC_STEPS = 1600
# 시간에 따라 변하는 조건이 있으면 그래프에 그 모양이 보이도록 시각을 더 남긴다. 결과 파일이 커지므로 여기까지만 남긴다.
const LARGEST_SAVED_COUNT = 200
# 간격을 두 배로 했을 때의 변화가 온도 범위의 이 비율보다 작으면 멈춘다.
const TIME_STEP_TOLERANCE = 0.01
# 온도가 갑자기 바뀌는 처음에는 간격을 줄여도 변화가 늦게 준다. 전체 시간의 이 비율이 지난 뒤부터 견준다.
const COMPARED_FROM = 0.1

"""
    TimeStepChange

시간 간격을 두 배로 해서 다시 풀었을 때 온도가 바뀐 크기 (K). 전체 시간의 처음 $(round(Int, 100 * COMPARED_FROM))%는 견주지 않는다.

- `largest_K`: 가장 많이 바뀐 자리와 시각의 차이. `span_K`: 온도의 범위. 처음 온도와 경계에 준 온도를 함께 본다.
- `time_step_s`: 확인한 시간 간격 (두 배로 하기 전).
- `shortest_change_s`: 시간에 따라 변하는 조건의 가장 짧은 변화. 없으면 `Inf`다. 두 배로 한 간격이 이보다 길면 두 풀이가 모두 변화를 놓쳤을 수 있다 (`misses_change`).
"""
struct TimeStepChange
    largest_K::Float64
    span_K::Float64
    time_step_s::Float64
    shortest_change_s::Float64
end

misses_change(change::TimeStepChange) = 2 * change.time_step_s > change.shortest_change_s * (1 + 1e-9)

change_share(change::TimeStepChange) = change.span_K > 0 ? change.largest_K / change.span_K : 0.0

"""
    solve_with_time_step!(log, problem, space, time) -> (TransientHeatResult, TimeStepChange 또는 nothing)

`[time]`의 `time_step`이 자동이면 $(SAVED_TIME_COUNT)단계에서 (시간의 표가 있으면 표의 시각이 단계의 끝에 오는 수에서) 시작해, 간격을 반으로 줄여도 온도가 온도 범위의 $(round(Int, 100 * TIME_STEP_TOLERANCE))%보다 적게 바뀔 때까지 줄인다.
시간에 따라 변하는 조건 (`TimedValue`)이 있으면, 처음부터 간격을 가장 짧은 변화의 절반보다 짧게 하고, 가장 뜨겁고 찬 때의 온도도 남긴다.
사용자가 정했으면 그 값으로 풀고, 두 배로도 한 번 풀어서 변화를 잰다. 단계의 수가 홀수면 재지 못한다 (`nothing`).
"""
function solve_with_time_step!(log::NuriCore.DecisionLog, problem::HeatProblem3D, space::Q1Space, time::AbstractDict)
    end_time_s = Float64(required_entry(time, "end_time"))
    asked = get(time, "time_step", "auto")
    is_automatic = NuriCore.is_auto_value(asked)
    shortest_s = shortest_change(problem)
    is_timed = isfinite(shortest_s)
    first_step_s = is_automatic ? end_time_s / first_step_count(problem, end_time_s, shortest_s) : Float64(asked)
    step_count = count_time_steps(problem, end_time_s, first_step_s)
    operator = assemble_operator(problem, space)
    solve(steps, every) = solve_transient(operator; end_time_s=end_time_s, time_step_s=end_time_s / steps, save_every=every, keeps_extremes=is_timed)
    change_of(fine, coarse, step_s) = time_step_change(fine, coarse, step_s, shortest_s)
    if !is_automatic
        push!(log, NuriCore.SettingDecision("time.time_step", first_step_s, :user, "사용자가 직접 정한 값"))
        every = NuriCore.decide_setting!(log, time, "save_every"; name="time.save_every") do
            (cld(step_count, SAVED_TIME_COUNT), "$(SAVED_TIME_COUNT)개까지 고르게 남김")
        end
        result = solve(step_count, every)
        return result, iseven(step_count) ? change_of(result, solve(step_count ÷ 2, every), first_step_s) : nothing
    end
    if haskey(time, "save_every") && !NuriCore.is_auto_value(time["save_every"])
        throw(ArgumentError("save_every needs a time_step; the automatic time step always saves $(SAVED_TIME_COUNT) times"))
    end
    saved_count = is_timed ? step_count : SAVED_TIME_COUNT
    while saved_count > LARGEST_SAVED_COUNT
        saved_count ÷= 2
    end
    coarse = solve(step_count, step_count ÷ saved_count)
    while true
        step_count *= 2
        result = solve(step_count, step_count ÷ saved_count)
        change = change_of(result, coarse, end_time_s / step_count)
        is_enough = change_share(change) <= TIME_STEP_TOLERANCE
        if is_enough || 2 * step_count > LARGEST_AUTOMATIC_STEPS
            text = "간격을 두 배로 해도 온도가 온도 범위의 $(round(100 * change_share(change); sigdigits=2))%까지만 바뀜" *
                   (is_timed ? ". 시간에 따라 변하는 조건의 가장 짧은 변화는 $(round(shortest_s; sigdigits=3))초" : "")
            push!(log, NuriCore.SettingDecision("time.time_step", end_time_s / step_count, :auto,
                  is_enough && !misses_change(change) ? "$(step_count)단계: $(text)" : "주의: $(step_count)단계까지 줄였지만 $(text)"),
                  NuriCore.SettingDecision("time.save_every", step_count ÷ saved_count, :auto, "시각 $(saved_count)개를 고르게 남김"))
            return result, change
        end
        coarse = result
    end
end

# 자동일 때 처음 견주는 단계의 수. 표의 시각이 모두 단계의 끝에 오는 수 ($(SAVED_TIME_COUNT)~$(LARGEST_SAVED_COUNT), 없으면 $(SAVED_TIME_COUNT))의 1, 2, 4, …배이고,
# 간격이 가장 짧은 변화의 절반보다 길지 않게 한다. 열을 끄는 시각이 단계의 가운데에 오면, 그 단계의 열이 많거나 적어져 오차가 천천히 준다.
function first_step_count(problem::HeatProblem3D, end_time_s::Real, shortest_s::Real)
    times_s = reduce(vcat, (value.signal.times for value in problem_values(problem) if value isa TimedValue && value.signal isa NuriCore.TableSignal); init=Float64[])
    is_on_step(time_s, count) = abs(time_s * count / end_time_s - round(time_s * count / end_time_s)) < 1e-6
    aligned = findfirst(count -> all(time_s -> is_on_step(time_s, count), times_s), SAVED_TIME_COUNT:LARGEST_SAVED_COUNT)
    count = aligned === nothing ? SAVED_TIME_COUNT : SAVED_TIME_COUNT + aligned - 1
    while end_time_s / count > shortest_s / 2 * (1 + 1e-9) && 4 * count <= LARGEST_AUTOMATIC_STEPS
        count *= 2
    end
    return count
end

# 두 풀이가 함께 남긴 시각에서 온도의 가장 큰 차이.
function time_step_change(fine::TransientHeatResult, coarse::TransientHeatResult, time_step_s::Real, shortest_change_s::Real)
    end_time_s = fine.times_s[end]
    largest_K = 0.0
    for (time_s, temperature_K) in zip(coarse.times_s, coarse.temperatures_K)
        position = searchsortedfirst(fine.times_s, time_s - 1e-9 * end_time_s)
        is_shared = position <= length(fine.times_s) && fine.times_s[position] <= time_s + 1e-9 * end_time_s
        if is_shared && time_s >= COMPARED_FROM * end_time_s
            largest_K = max(largest_K, maximum(abs, temperature_K .- fine.temperatures_K[position]))
        end
    end
    lowest_K, highest_K = temperature_range(fine)
    if isfinite(shortest_change_s)
        # 가장 뜨거운 때와 찬 때는 두 풀이에서 시각이 다를 수 있다. 처음 10% 안에 있어도 견준다.
        # 조건의 온도는 두 풀이에서 같으므로 넣지 않는다. 넣으면 부품이 조건의 온도에 닿지 않을 때 차이를 놓친다.
        largest_K = max(largest_K, maximum(abs, solved_temperature_range(fine) .- solved_temperature_range(coarse)))
    end
    return TimeStepChange(largest_K, highest_K - lowest_K, time_step_s, shortest_change_s)
end

# 남긴 모든 시각의 온도와 경계에 준 온도의 범위 (K).
function temperature_range(result::TransientHeatResult)
    return extrema([given_temperatures(result.operator.problem); solved_temperature_range(result)...])
end

# 남긴 모든 시각에서 부품의 가장 낮은 온도와 가장 높은 온도 (K).
function solved_temperature_range(result::TransientHeatResult)
    found = [temperature_extremes(result.operator.space, temperature_K) for temperature_K in result.temperatures_K]
    return minimum(entry.lowest[1] for entry in found), maximum(entry.highest[1] for entry in found)
end
