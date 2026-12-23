# 내부 유동 포트의 시간 변화: 속도나 압력에 곱하는 계수 g(t).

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
    TableSignal(times, factors; repeat=false)

표의 값 사이를 직선으로 잇는다. 표 밖에서는 끝 값을 쓴다. `repeat`이면 마지막 시각을 주기로 되풀이한다
(첫 시각은 0, 첫 값과 마지막 값은 같아야 한다).
"""
struct TableSignal
    times::Vector{Float64}
    factors::Vector{Float64}
    repeat::Bool
end

function TableSignal(times::AbstractVector, factors::AbstractVector; repeat::Bool=false)
    if length(times) != length(factors) || length(times) < 2
        throw(ArgumentError("a time table needs the same number of times and factors, at least 2; got $(length(times)) and $(length(factors))"))
    end
    if any(diff(times) .<= 0)
        throw(ArgumentError("table times must increase, got $(times)"))
    end
    if repeat && (times[1] != 0 || factors[1] != factors[end])
        throw(ArgumentError("a repeating table must start at time 0 and end with its first factor"))
    end
    return TableSignal(collect(Float64, times), collect(Float64, factors), repeat)
end

function (signal::TableSignal)(t)
    times, factors = signal.times, signal.factors
    place = signal.repeat ? mod(t, times[end]) : clamp(t, times[1], times[end])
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

# 정상 해가 있는 포트인지
is_steady_signal(signal) = false
is_steady_signal(signal::Union{ConstantSignal, AdjustableFactor}) = true

# 되풀이하는 주기 (s). 되풀이하지 않으면 `nothing`
signal_period(signal) = nothing
signal_period(signal::SineSignal) = 1 / signal.frequency_hz
signal_period(signal::TableSignal) = signal.repeat ? signal.times[end] : nothing

# g(t)의 최솟값과 최댓값
factor_range(signal::ConstantSignal) = (1.0, 1.0)
factor_range(signal::AdjustableFactor) = (signal.value, signal.value)
factor_range(signal::SineSignal) = (signal.mean - abs(signal.amplitude), signal.mean + abs(signal.amplitude))
factor_range(signal::TableSignal) = extrema(signal.factors)
