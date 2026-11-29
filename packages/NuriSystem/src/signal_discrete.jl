# 주기적으로 표본을 갱신하는 원천과 상승 가장자리 표본 유지 블록을 정의한다.

abstract type IndexedSignalSource <: Block end
abstract type SampledSignalSource <: IndexedSignalSource end
abstract type RandomSignalSource <: SampledSignalSource end

mutable struct SignalIndexMode
    index::Int
end

n_inputs(::IndexedSignalSource) = 0
n_outputs(::IndexedSignalSource) = 1
has_direct_feedthrough(::IndexedSignalSource) = false
n_events(::IndexedSignalSource) = 1
event_directions(::IndexedSignalSource) = [1]
event_terminal(::IndexedSignalSource) = [true]

function simulation_internal_state(block::IndexedSignalSource)
    return SignalIndexMode(signal_index(block, 0.0))
end

function event_values!(guards, block::IndexedSignalSource, x, u, t, mode)
    next_sample_s = indexed_start_s(block, mode.index + 1)
    guards[1] = t - next_sample_s
    return nothing
end

function apply_event!(x, ::IndexedSignalSource, u, t, index, mode)
    mode.index += 1
    return nothing
end

function refresh_mode!(mode, block::IndexedSignalSource, x, u, t)
    # 양쪽 경계를 포함하여 사건이 아직 바꾸지 않은 모드를 유지한다.
    if t < indexed_start_s(block, mode.index) || t > indexed_start_s(block, mode.index + 1)
        mode.index = signal_index(block, t)
    end
    return nothing
end

function start_mode!(mode, block::IndexedSignalSource, x, u, t, x_probe, u_probe, t_probe)
    mode.index = signal_index(block, t)
    return nothing
end

function indexed_start_s(block::SampledSignalSource, index)
    if index < 0
        return -Inf
    end
    return block.offset_s + index * block.sample_time_s
end

function signal_index(block::SampledSignalSource, t)
    if t < block.offset_s
        return -1
    end
    index = floor(Int, (t - block.offset_s) / block.sample_time_s)
    # 나눗셈의 반올림이 경계 양쪽을 바꿀 수 있어 정의와 같은 시각을 비교한다.
    if t < indexed_start_s(block, index)
        return index - 1
    elseif t >= indexed_start_s(block, index + 1)
        return index + 1
    end
    return index
end

function checked_sample_time(sample_time_s, offset_s)
    period_s = signal_parameter(sample_time_s, "sample time")
    offset = signal_parameter(offset_s, "sample offset")
    if period_s <= 0
        throw(ArgumentError("sample time must be positive"))
    end
    return period_s, offset
end

function count_parameter(value, name)
    signal_parameter(value, name)
    if !isinteger(value)
        throw(ArgumentError("$name must be an integer"))
    end
    # 출력은 Float64이므로 정확히 나타낼 수 있는 정수 |n| ≤ 2⁵³만 받는다.
    # Int64로 보관한다 (BigInt는 출력마다 할당해 E1이 몇 배 느렸다, 문제 기록 027 2.9).
    if abs(value) > 2.0^53
        throw(ArgumentError("$name must be an integer with magnitude at most 2^53"))
    end
    return Int64(value)
end

"""
    Counter(; sample_time_s=1, offset_s=0, initial_count=0, reset_count=0, maximum_count=2^31-1)

tₖ = offset_s + k sample_time_s [s]에서 k ≥ 1마다 계수를 1 늘린다.
y = maximum_count 다음 표본에서는 reset_count로 돌아간다. k ≤ 0에서는
y = initial_count다. 계수는 무차원 정수다.
"""
struct Counter <: SampledSignalSource
    sample_time_s::Float64
    offset_s::Float64
    initial_count::Int64
    reset_count::Int64
    maximum_count::Int64

    function Counter(; sample_time_s=1, offset_s=0, initial_count=0, reset_count=0, maximum_count=2^31-1)
        period_s, offset = checked_sample_time(sample_time_s, offset_s)
        initial = count_parameter(initial_count, "Counter initial count")
        reset = count_parameter(reset_count, "Counter reset count")
        maximum = count_parameter(maximum_count, "Counter maximum count")
        if initial >= maximum || reset >= maximum
            throw(ArgumentError("Counter initial and reset counts must be less than the maximum count"))
        end
        return new(period_s, offset, initial, reset, maximum)
    end
end

function outputs!(y, block::Counter, x, u, t)
    y[1] = block.initial_count
    return nothing
end

function sample_value(block::Counter, mode, index)
    count = block.initial_count + max(index, 0)
    if count <= block.maximum_count
        return Float64(count)
    end
    steps_after_reset = count - block.maximum_count - 1
    cycle_length = block.maximum_count - block.reset_count + 1
    return Float64(block.reset_count + mod(steps_after_reset, cycle_length))
end

const MCG16807_MODULUS = Int64(2^31 - 1)

mutable struct RandomSampleState
    index::Int
    generator::Int64
    samples::Vector{Float64}
end

function checked_random_schedule(seed, sample_time_s, offset_s)
    period_s, offset = checked_sample_time(sample_time_s, offset_s)
    signal_parameter(seed, "random seed")
    if !isinteger(seed) || seed < 0 || seed >= MCG16807_MODULUS
        throw(ArgumentError("random seed must be an integer between 0 and 2147483646"))
    end
    if offset < 0 || offset >= period_s
        throw(ArgumentError("random sample offset must be in [0, sample time)"))
    end
    return Int64(seed), period_s, offset
end

"""
    RandomNumber(; mean=0, variance=1, seed=0, sample_time_s=1, offset_s=0)

tₖ = offset_s + k sample_time_s [s]에서 y = mean + √variance · Nₖ를 뽑아 유지한다.
Nₖ는 mcg16807 균일수에 극좌표법을 적용한 표준 정규수다. t < offset_s의 y는 0이다.
평균은 출력의 SI 단위, 분산은 출력 단위의 제곱이다.
"""
struct RandomNumber <: RandomSignalSource
    mean::Float64
    standard_deviation::Float64
    seed::Int64
    sample_time_s::Float64
    offset_s::Float64

    function RandomNumber(; mean=0, variance=1, seed=0, sample_time_s=1, offset_s=0)
        average = signal_parameter(mean, "RandomNumber mean")
        spread = signal_parameter(variance, "RandomNumber variance")
        if spread < 0
            throw(ArgumentError("RandomNumber variance must be nonnegative"))
        end
        seed, period_s, offset = checked_random_schedule(seed, sample_time_s, offset_s)
        return new(average, sqrt(spread), seed, period_s, offset)
    end
end

"""
    UniformRandomNumber(; minimum=0, maximum=1, seed=0, sample_time_s=1, offset_s=0)

tₖ = offset_s + k sample_time_s [s]에서 y = minimum + (maximum − minimum) Uₖ를
뽑아 유지한다. Uₖ는 mcg16807의 균일수다. t < offset_s의 y는 0이다.
minimum과 maximum은 출력의 SI 단위를 쓴다.
"""
struct UniformRandomNumber <: RandomSignalSource
    minimum::Float64
    maximum::Float64
    seed::Int64
    sample_time_s::Float64
    offset_s::Float64

    function UniformRandomNumber(; minimum=0, maximum=1, seed=0, sample_time_s=1, offset_s=0)
        lower = signal_parameter(minimum, "UniformRandomNumber minimum")
        upper = signal_parameter(maximum, "UniformRandomNumber maximum")
        if upper < lower
            throw(ArgumentError("UniformRandomNumber maximum must be at least the minimum"))
        end
        seed, period_s, offset = checked_random_schedule(seed, sample_time_s, offset_s)
        return new(lower, upper, seed, period_s, offset)
    end
end

function simulation_internal_state(block::RandomSignalSource)
    # MATLAB에서 씨앗 0은 별도 시작 상태를 사용한다.
    generator = block.seed == 0 ? 1144108930 : mod(block.seed * 65536, MCG16807_MODULUS)
    return RandomSampleState(signal_index(block, 0.0), generator, Float64[])
end

function next_mcg_uniform!(state)
    state.generator = mod(16807 * state.generator, MCG16807_MODULUS)
    return state.generator / MCG16807_MODULUS
end

function next_mcg_normal!(state)
    # 단위원 안의 두 균일수를 극좌표법으로 바꾸고 첫 번째 값만 쓴다.
    while true
        first_value = 2 * next_mcg_uniform!(state) - 1
        second_value = 2 * next_mcg_uniform!(state) - 1
        radius_squared = first_value^2 + second_value^2
        if 0 < radius_squared < 1
            return first_value * sqrt(-2 * log(radius_squared) / radius_squared)
        end
    end
end

function draw_sample!(block::RandomNumber, state)
    return block.mean + block.standard_deviation * next_mcg_normal!(state)
end

function draw_sample!(block::UniformRandomNumber, state)
    return block.minimum + (block.maximum - block.minimum) * next_mcg_uniform!(state)
end

function sample_value(block::RandomSignalSource, state, index)
    if index < 0
        return 0.0
    end
    while length(state.samples) <= index
        push!(state.samples, draw_sample!(block, state))
    end
    return state.samples[index + 1]
end

function outputs!(y, ::RandomSignalSource, x, u, t)
    y[1] = 0.0
    return nothing
end

function simulation_output!(y, block::SampledSignalSource, x, u, t, mode, workspace)
    y[1] = sample_value(block, mode, mode.index)
    return nothing
end

"""
    AsynchronousSampleHold(; initial_output=0)

입력은 (U, T) 순이다. T ≤ 0에서 T > 0으로 바뀔 때 y = U를 저장하고 다음
상승 가장자리까지 유지한다. 시작에서는 y = initial_output이다.
U와 y는 같은 SI 단위를 쓰며 T는 해당 트리거의 SI 단위를 쓴다.
"""
struct AsynchronousSampleHold <: Block
    initial_output::Float64

    function AsynchronousSampleHold(; initial_output=0)
        return new(signal_parameter(initial_output, "AsynchronousSampleHold initial output"))
    end
end

mutable struct SampleHoldMode
    held::Float64
    edge::SignalEdgeState
end

n_inputs(::AsynchronousSampleHold) = 2
n_outputs(::AsynchronousSampleHold) = 1
has_direct_feedthrough(::AsynchronousSampleHold) = false
n_events(::AsynchronousSampleHold) = 2
event_directions(::AsynchronousSampleHold) = [1, -1]
event_terminal(::AsynchronousSampleHold) = [true, true]
checks_edges(::AsynchronousSampleHold) = true

function simulation_internal_state(block::AsynchronousSampleHold)
    return SampleHoldMode(block.initial_output, SignalEdgeState())
end

function outputs!(y, block::AsynchronousSampleHold, x, u, t)
    y[1] = block.initial_output
    return nothing
end

function simulation_output!(y, ::AsynchronousSampleHold, x, u, t, mode, workspace)
    y[1] = mode.held
    return nothing
end

function event_values!(guards, ::AsynchronousSampleHold, x, u, t, mode)
    fill!(guards, u[2])
    return nothing
end

function apply_event!(x, ::AsynchronousSampleHold, u, t, index, mode)
    if index == 1
        mode.held = u[1]
    end
    return mark_signal_edge!(mode.edge, :rising, index, u[2], t)
end

function start_mode!(mode, ::AsynchronousSampleHold, x, u, t, x_probe, u_probe, t_probe)
    return start_signal_edge!(mode.edge, u[2])
end

function after_events!(x, ::AsynchronousSampleHold, u, t, mode)
    if jumped_signal_edge!(mode.edge, :rising, u[2], t)
        mode.held = u[1]
        return true
    end
    return false
end
