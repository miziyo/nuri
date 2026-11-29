# 반복 수열의 구간 번호와 구간별 선형 출력을 정의한다.

function sequence_values(values, name)
    if !isa(values, AbstractVector)
        throw(ArgumentError("RepeatingSequence $name must be a vector"))
    end
    return [signal_parameter(value, "RepeatingSequence $name value") for value in values]
end

"""
    RepeatingSequence(; initial_output=0, offset_s=0, signal_type=:discontinuous,
                      durations_s=[1, 1], start_values=[0, 2], end_values=[1, 1])

t < offset_s이면 y = initial_output이다. 이후 주기 P = Σ durations_s [s]를
되풀이한다. 구간 i에서는 y = start_values[i] + (끝값 − start_values[i]) (t − tᵢ)/durations_s[i]다.
`:discontinuous`의 끝값은 end_values[i]다. `:continuous`는 다음 구간의
start_values를 쓰며, 마지막 구간은 첫 구간으로 이어진다. 값은 출력의 SI 단위다.
"""
struct RepeatingSequence <: IndexedSignalSource
    initial_output::Float64
    offset_s::Float64
    durations_s::Vector{Float64}
    start_values::Vector{Float64}
    finish_values::Vector{Float64}
    starts_s::Vector{Float64}
    period_s::Float64

    function RepeatingSequence(; initial_output=0, offset_s=0, signal_type=:discontinuous,
                                durations_s=[1, 1], start_values=[0, 2], end_values=[1, 1])
        if signal_type ∉ (:discontinuous, :continuous)
            throw(ArgumentError("invalid RepeatingSequence signal type: $signal_type"))
        end
        initial = signal_parameter(initial_output, "RepeatingSequence initial output")
        offset = signal_parameter(offset_s, "RepeatingSequence offset")
        durations = sequence_values(durations_s, "durations")
        starts = sequence_values(start_values, "start values")
        finishes = sequence_values(end_values, "end values")
        count = length(durations)
        if count < 1 || count > 100 || any(duration -> duration <= 0, durations)
            throw(ArgumentError("RepeatingSequence requires 1 to 100 positive durations"))
        end
        if length(starts) != count
            throw(ArgumentError("RepeatingSequence durations and start values must have the same length"))
        end
        if signal_type == :continuous
            finishes = vcat(starts[2:end], first(starts))
        elseif length(finishes) != count
            throw(ArgumentError("RepeatingSequence durations and end values must have the same length"))
        end
        period_s = signal_parameter(sum(durations), "RepeatingSequence period")
        starts_s = vcat(0.0, cumsum(durations)[1:end-1])
        return new(initial, offset, durations, starts, finishes, starts_s, period_s)
    end
end

function indexed_start_s(block::RepeatingSequence, index)
    if index < 0
        return -Inf
    end
    cycle, segment = divrem(index, length(block.durations_s))
    return block.offset_s + cycle * block.period_s + block.starts_s[segment + 1]
end

function signal_index(block::RepeatingSequence, t)
    if t < block.offset_s
        return -1
    end
    count = length(block.durations_s)
    cycle = floor(Int, (t - block.offset_s) / block.period_s)
    cycle_start_s = block.offset_s + cycle * block.period_s
    index = cycle * count + searchsortedlast(block.starts_s, t - cycle_start_s) - 1
    if t < indexed_start_s(block, index)
        return index - 1
    elseif t >= indexed_start_s(block, index + 1)
        return index + 1
    end
    return index
end

function outputs!(y, block::RepeatingSequence, x, u, t)
    y[1] = block.initial_output
    return nothing
end

function simulation_output!(y, block::RepeatingSequence, x, u, t, mode, workspace)
    index = mode.index
    if index < 0
        y[1] = block.initial_output
        return nothing
    end
    segment = mod(index, length(block.durations_s)) + 1
    fraction = (t - indexed_start_s(block, index)) / block.durations_s[segment]
    start = block.start_values[segment]
    finish = block.finish_values[segment]
    y[1] = start + (finish - start) * fraction
    return nothing
end
