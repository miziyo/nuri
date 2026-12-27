# 시간으로 정해지는 물리 신호와 시간 경계의 모드를 정의한다.

mutable struct SignalMode{Region}
    region::Region
end

function signal_parameter(value, name)
    if !isa(value, Real)
        throw(ArgumentError("$name must be a real number"))
    end
    converted = Float64(value)
    if !isfinite(converted)
        throw(ArgumentError("$name must be finite"))
    end
    return converted
end

"""
    Ramp(; slope=1, start_time_s=0, initial_output=0, zero_crossing=true)

시작 전에는 y = initial_output, 이후에는 y = initial_output + slope (t − start_time_s)다.
시각은 [s], 기울기는 출력의 SI 단위/[s]다. 감시를 켜면 시작 전(0)과 후(1) 모드를
걸음 안에서 고정하고 g = t − start_time_s의 상승 교차에서 전환한다.
"""
struct Ramp <: Block
    slope::Float64
    start_time_s::Float64
    initial_output::Float64
    zero_crossing::Bool

    function Ramp(; slope=1, start_time_s=0, initial_output=0, zero_crossing=true)
        return new(signal_parameter(slope, "Ramp slope"),
            signal_parameter(start_time_s, "Ramp start time"),
            signal_parameter(initial_output, "Ramp initial output"), zero_crossing)
    end
end

const TimedSignalSource = Union{Step, Ramp}

n_inputs(::Ramp) = 0
n_outputs(::Ramp) = 1
has_direct_feedthrough(::Ramp) = false

function outputs!(y, block::Ramp, x, u, t)
    region = t < block.start_time_s ? 0 : 1
    y[1] = ramp_value(block, region, t)
    return nothing
end

function ramp_value(block, region, t)
    if region == 0
        return block.initial_output
    end
    return block.initial_output + block.slope * (t - block.start_time_s)
end

n_events(block::TimedSignalSource) = Int(block.zero_crossing)
event_directions(block::TimedSignalSource) = block.zero_crossing ? [1] : Int[]
event_terminal(block::TimedSignalSource) = fill(true, n_events(block))
signal_start_time_s(block::Step) = block.t_step
signal_start_time_s(block::Ramp) = block.start_time_s

function simulation_internal_state(block::TimedSignalSource)
    if !block.zero_crossing
        return nothing
    end
    # 시작 시각의 출력이 하류 블록의 초기 모드 계산에도 쓰인다.
    return SignalMode(signal_start_time_s(block) <= 0 ? 1 : 0)
end

# 시간으로 지정한 계단은 t = t_step에서 오른쪽 값이다. 교차 시각을 몇 ulp 뒤로 반올림해도
# 이 계단 자체의 사건이 대기 중이고 지정한 시각에 도달했을 때만 적용을 기다린다.
function record_rounded_event(block::Step, mode::SignalMode, x, u, t, gap_s, index)
    return block.zero_crossing && mode.region == 0 && index == 1 && t >= block.t_step &&
        0 < gap_s <= 8 * eps(t + gap_s)
end

function simulation_output!(y, block::Step, x, u, t, mode::SignalMode, workspace)
    y[1] = mode.region == 0 ? block.before : block.after
    return nothing
end

function simulation_output!(y, block::Ramp, x, u, t, mode::SignalMode, workspace)
    y[1] = ramp_value(block, mode.region, t)
    return nothing
end

function event_values!(g, block::TimedSignalSource, x, u, t, mode)
    g[1] = t - signal_start_time_s(block)
    return nothing
end

function apply_event!(x, ::TimedSignalSource, u, t, index, mode)
    mode.region = 1
    return nothing
end

function refresh_mode!(mode, block::TimedSignalSource, x, u, t)
    start_time_s = signal_start_time_s(block)
    if t < start_time_s
        mode.region = 0
    elseif t > start_time_s
        mode.region = 1
    end
    return nothing
end

function start_mode!(mode, block::TimedSignalSource, x, u, t, x_probe, u_probe, t_probe)
    mode.region = t < signal_start_time_s(block) ? 0 : 1
    return nothing
end

"""
    SineWave(; amplitude=1, bias=0, frequency_Hz=nothing, angular_frequency_rad_s=nothing, phase_rad=0)

y = amplitude sin(ω t + phase_rad) + bias. 진폭과 바이어스는 출력의 SI 단위다.
t는 [s], 위상은 [rad]다. ω는 [rad/s]로 직접 주거나 주파수 [Hz]에 2π를 곱해
정한다. 두 주파수를 함께 줄 수 없고, 생략하면 1 Hz를 쓴다.
"""
struct SineWave <: Block
    amplitude::Float64
    bias::Float64
    angular_frequency_rad_s::Float64
    phase_rad::Float64

    function SineWave(; amplitude=1, bias=0, frequency_Hz=nothing,
            angular_frequency_rad_s=nothing, phase_rad=0)
        if !isnothing(frequency_Hz) && !isnothing(angular_frequency_rad_s)
            throw(ArgumentError("SineWave accepts only one frequency"))
        end
        if isnothing(angular_frequency_rad_s)
            frequency = isnothing(frequency_Hz) ? 1.0 : signal_parameter(frequency_Hz, "SineWave frequency")
            angular_frequency_rad_s = 2pi * frequency
        end
        return new(signal_parameter(amplitude, "SineWave amplitude"),
            signal_parameter(bias, "SineWave bias"),
            signal_parameter(angular_frequency_rad_s, "SineWave angular frequency"),
            signal_parameter(phase_rad, "SineWave phase"))
    end
end

n_inputs(::SineWave) = 0
n_outputs(::SineWave) = 1
has_direct_feedthrough(::SineWave) = false

function outputs!(y, block::SineWave, x, u, t)
    y[1] = block.amplitude * sin(block.angular_frequency_rad_s * t + block.phase_rad) + block.bias
    return nothing
end
