# 설정마다 "자동" 체크를 두는 자동 설정 층이다.
# 툴이 고른 값과 이유를 기록하여 사용자가 확인하고 바꿀 수 있게 한다.

"""
    SettingDecision(name, value, mode, reason, estimate)

설정 하나에 대한 판단 기록이다.

# 인자
- `name`: 설정 이름 (예: `"grid.max_level"`).
- `value`: 정해진 값.
- `mode`: `:user` (사용자가 직접 정함), `:auto` (툴이 정하고 적용함),
  `:suggest` (툴이 추천만 하고 적용하지 않음).
- `reason`: 고른 이유. 사람이 읽는 한국어 문장이다.
- `estimate`: 추정 영향 (목표값의 상대 변화, 무차원). 모르면 `nothing`.
"""
struct SettingDecision
    name::String
    value::Any
    mode::Symbol
    reason::String
    estimate::Union{Nothing, Float64}
end

const DECISION_MODES = (:user, :auto, :suggest)

function SettingDecision(name, value, mode, reason; estimate=nothing)
    if !(mode in DECISION_MODES)
        throw(ArgumentError("decision mode must be one of $(DECISION_MODES), got $(repr(mode))"))
    end
    return SettingDecision(String(name), value, mode, String(reason), estimate)
end

"""
    DecisionLog()

판단 기록을 순서대로 모은다. `decision_report`로 사람이 읽는 표를 만든다.
"""
struct DecisionLog
    decisions::Vector{SettingDecision}
end

DecisionLog() = DecisionLog(SettingDecision[])

function Base.push!(log::DecisionLog, decision::SettingDecision)
    push!(log.decisions, decision)
    return log
end

Base.length(log::DecisionLog) = length(log.decisions)
Base.iterate(log::DecisionLog, state...) = iterate(log.decisions, state...)

"""
    is_auto_value(value) -> Bool

케이스 파일의 값이 자동 체크 (`"auto"`)인지 판단한다.
"""
is_auto_value(value) = value isa AbstractString && value == "auto"

"""
    decide_setting!(auto_rule, log, params, key; name=key, default="auto") -> value

`params[key]`가 `"auto"`이거나 없으면 (기본값이 `"auto"`일 때) `auto_rule()`을 불러
값과 이유를 정하고 `:auto`로 기록한다. 사용자가 값을 적었으면 그 값을 `:user`로 기록한다.

`auto_rule()`은 `(value, reason)`을 반환해야 한다. `do` 블록으로 쓸 수 있다.
"""
function decide_setting!(auto_rule, log::DecisionLog, params::AbstractDict, key::AbstractString;
                         name=key, default="auto")
    raw = get(params, key, default)
    if is_auto_value(raw)
        value, reason = auto_rule()
        push!(log, SettingDecision(name, value, :auto, reason))
        return value
    end
    push!(log, SettingDecision(name, raw, :user, "사용자가 직접 정한 값"))
    return raw
end

"""
    decision_report(log) -> String

판단 기록을 한 줄씩 적은 문자열을 반환한다.
형식: `[auto] grid.max_level = 5 — 이유 (추정 영향 0.4%)`.
"""
function decision_report(log::DecisionLog)
    lines = String[]
    for decision in log.decisions
        line = "[$(decision.mode)] $(decision.name) = $(repr(decision.value)) — $(decision.reason)"
        if decision.estimate !== nothing
            percent = round(100 * decision.estimate; sigdigits=2)
            line *= " (추정 영향 $(percent)%)"
        end
        push!(lines, line)
    end
    return join(lines, "\n")
end
