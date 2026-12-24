# 케이스의 `time_profile`: 조건의 값에 곱하는 시간의 함수 g(t). 내부 유동의 포트와 고체의 열 조건이 함께 쓴다.

"""
    ConstantSignal()

변하지 않는 값: g(t) = 1.
"""
struct ConstantSignal end

(signal::ConstantSignal)(t) = 1.0

"""
    SineSignal(frequency_hz, amplitude; mean=1.0)

맥동: g(t) = mean + amplitude sin(2π f t).
"""
struct SineSignal
    frequency_hz::Float64
    amplitude::Float64
    mean::Float64
end

function SineSignal(frequency_hz::Real, amplitude::Real; mean::Real=1.0)
    if !isfinite(frequency_hz) || frequency_hz <= 0
        throw(ArgumentError("sine frequency_hz must be positive, got $(frequency_hz)"))
    end
    return SineSignal(Float64(frequency_hz), Float64(amplitude), Float64(mean))
end

(signal::SineSignal)(t) = signal.mean + signal.amplitude * sin(2 * pi * signal.frequency_hz * t)

"""
    TableSignal(times, factors; repeat=false, jumps=false)

표의 값 사이를 직선으로 잇는다. 표 밖에서는 끝 값을 쓴다. `repeat`이면 마지막 시각을 주기로 되풀이한다
(첫 시각은 0, 첫 값과 마지막 값은 같아야 한다). `jumps`이면 같은 시각을 두 번 적어 값을 갑자기 바꿀 수 있다. 그 시각의 값은 뒤의 값이다.
"""
struct TableSignal
    times::Vector{Float64}
    factors::Vector{Float64}
    repeat::Bool
end

function TableSignal(times::AbstractVector, factors::AbstractVector; repeat::Bool=false, jumps::Bool=false)
    if length(times) != length(factors) || length(times) < 2
        throw(ArgumentError("a time table needs the same number of times and factors, at least 2; got $(length(times)) and $(length(factors))"))
    end
    if !all(isfinite, times) || !all(isfinite, factors)
        throw(ArgumentError("a time table needs finite numbers"))
    end
    gaps = diff(times)
    is_ordered = jumps ? all(>=(0), gaps) && times[end] > times[1] && !any((gaps[1:end-1] .== 0) .& (gaps[2:end] .== 0)) : all(>(0), gaps)
    if !is_ordered
        throw(ArgumentError(jumps ? "table times must not decrease, and a time can be written at most twice; got $(times)" : "table times must increase, got $(times)"))
    end
    if repeat && (times[1] != 0 || factors[1] != factors[end])
        throw(ArgumentError("a repeating table must start at time 0 and end with its first factor"))
    end
    return TableSignal(collect(Float64, times), collect(Float64, factors), repeat)
end

function (signal::TableSignal)(t)
    times, factors = signal.times, signal.factors
    place = signal.repeat ? mod(t, times[end]) : t
    if place < times[1] || place >= times[end]
        return place < times[1] ? factors[1] : factors[end]
    end
    upper = clamp(searchsortedlast(times, place) + 1, 2, length(times))
    share = (place - times[upper - 1]) / (times[upper] - times[upper - 1])
    return (1 - share) * factors[upper - 1] + share * factors[upper]
end

"""
    AdjustableFactor(value)

밖에서 바꾸는 값: g = `value`. 다른 계산 (예: 1D 회로)이 포트의 속도나 압력을 정할 때 쓴다. 정상 풀이 동안에는 변하지 않는다고 본다.
"""
mutable struct AdjustableFactor
    value::Float64
end

(signal::AdjustableFactor)(t) = signal.value

"""
    is_steady_signal(signal) -> Bool

값이 시간에 따라 변하지 않는지 (정상 해가 있는지).
"""
is_steady_signal(signal) = false
is_steady_signal(signal::Union{ConstantSignal, AdjustableFactor}) = true

"""
    signal_period(signal) -> Float64 또는 nothing

되풀이하는 주기 (s). 되풀이하지 않으면 `nothing`이다.
"""
signal_period(signal) = nothing
signal_period(signal::SineSignal) = 1 / signal.frequency_hz
signal_period(signal::TableSignal) = signal.repeat ? signal.times[end] : nothing

"""
    factor_range(signal) -> (최솟값, 최댓값)

모든 시각에서 g(t)가 닿는 범위.
"""
factor_range(signal::ConstantSignal) = (1.0, 1.0)
factor_range(signal::AdjustableFactor) = (signal.value, signal.value)
factor_range(signal::SineSignal) = (signal.mean - abs(signal.amplitude), signal.mean + abs(signal.amplitude))
factor_range(signal::TableSignal) = extrema(signal.factors)

# 표에서 앞뒤 구간이 모두 이 배수보다 길면 그 구간은 갑자기 바뀌는 자리로 본다.
const RAMP_LENGTH_RATIO = 5

"""
    shortest_change(signal) -> Float64

g(t)의 모양을 놓치지 않으려면 시간 간격이 이 길이 (s)보다 짧아야 한다. 변하지 않으면 `Inf`다.
사인은 주기의 1/4, 표는 가장 짧은 구간이다. 긴 구간 사이의 짧은 구간 (예: 0.001초 만에 켜기)은 갑자기 바뀌는 자리이므로 빼고 본다.
"""
shortest_change(signal) = Inf
shortest_change(signal::SineSignal) = 1 / (4 * signal.frequency_hz)

function shortest_change(signal::TableSignal)
    lengths = diff(signal.times)
    function is_ramp(index)
        others = [lengths[other] for other in (index - 1, index + 1) if checkbounds(Bool, lengths, other)]
        return !isempty(others) && all(>=(RAMP_LENGTH_RATIO * lengths[index]), others)
    end
    return minimum(lengths[index] for index in eachindex(lengths) if lengths[index] > 0 && !is_ramp(index))
end

"""
    signal_from_table(entry, label; values_key="factors", jumps=false) -> SineSignal 또는 TableSignal

`time_profile` 표를 시간의 함수로 바꾼다.

- `type = "sine"`: `frequency_hz`, `amplitude`, `mean` (기본 1). 값은 mean + amplitude sin(2π f t)다.
- `type = "table"`: `times`, `values_key`의 목록, `repeat` (기본 `false`).

`label`은 오류 글에 쓰는 자리의 이름이다. `values_key`가 `"values"`이면 곱하는 수가 아니라 값 자체다. 그때 사인에는 `mean`도 적어야 한다.
"""
function signal_from_table(entry, label::AbstractString; values_key::AbstractString="factors", jumps::Bool=false)
    needed = Dict("sine" => ["frequency_hz", "amplitude"], "table" => ["times", values_key])
    optional = Dict("sine" => ["mean"], "table" => ["repeat"])
    kind = isa(entry, AbstractDict) ? get(entry, "type", nothing) : nothing
    if !haskey(needed, kind)
        throw(ArgumentError("$(label): time_profile needs type = \"sine\" or \"table\", got $(repr(entry))"))
    end
    unknown = sort([key for key in keys(entry) if key ∉ ["type"; needed[kind]; optional[kind]]])
    if !isempty(unknown)
        throw(ArgumentError("$(label): time_profile has unknown keys $(join(unknown, ", "))"))
    end
    for key in (kind == "sine" && values_key == "values" ? [needed[kind]; "mean"] : needed[kind])
        if !haskey(entry, key)
            throw(ArgumentError("$(label): a $(kind) time_profile needs $(key)"))
        end
    end
    if kind == "sine"
        return SineSignal(entry["frequency_hz"], entry["amplitude"]; mean=get(entry, "mean", 1.0))
    end
    return TableSignal(entry["times"], entry[values_key]; repeat=get(entry, "repeat", false), jumps=jumps)
end
