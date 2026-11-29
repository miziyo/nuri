# 한 기본 주기 동안 쌓인 적분의 차로 신호 성분을 구한다.

abstract type PeriodicSignalEstimator <: Block end
abstract type HarmonicSignalEstimator <: PeriodicSignalEstimator end

"""
    ConstantOffsetEstimator(; f0_Hz=60)

Z′ = u, Z(0) = 0을 적분하고 T = 1/f0_Hz [s]에 대해
y(t) = f0_Hz (Z(t) − Z(t − T))를 출력한다(모드 1). t < T이면 0이다(모드 0).
f0_Hz는 [Hz], Z는 입력의 SI 단위·[s], y는 입력과 같은 SI 단위다.
"""
struct ConstantOffsetEstimator <: PeriodicSignalEstimator
    f0_Hz::Float64

    function ConstantOffsetEstimator(; f0_Hz=60)
        return new(estimator_frequency(f0_Hz))
    end
end

"""
    RMSEstimator(; f0_Hz=60)

Z′ = u², Z(0) = 0을 적분하고 T = 1/f0_Hz [s]에 대해
y(t) = √|f0_Hz (Z(t) − Z(t − T))|를 출력한다(모드 1). t < T이면 0이다(모드 0).
f0_Hz는 [Hz], Z는 입력의 SI 단위²·[s], y는 입력과 같은 SI 단위다.
"""
struct RMSEstimator <: PeriodicSignalEstimator
    f0_Hz::Float64

    function RMSEstimator(; f0_Hz=60)
        return new(estimator_frequency(f0_Hz))
    end
end

"""
    HarmonicAmplitudePhaseEstimator(; f0_Hz=60, harmonic=1, amplitude_minimum=0.001)

θ = 2π harmonic f0_Hz t에서 Z′ = (u sin θ, u cos θ), Z(0) = 0을 적분한다.
t ≥ T = 1/f0_Hz [s]이면 (re, im) = f0_Hz (Z(t) − Z(t − T))로부터
A = 2√(re² + im²), Φ = atan(im, re)를 구한다(모드 1).
A < amplitude_minimum이면 Φ = 0, t < T이면 두 출력 모두 0이다(모드 0).
f0_Hz는 [Hz], A와 amplitude_minimum은 입력의 SI 단위, Φ는 [rad]다.
"""
struct HarmonicAmplitudePhaseEstimator <: HarmonicSignalEstimator
    f0_Hz::Float64
    harmonic::Int
    amplitude_minimum::Float64

    function HarmonicAmplitudePhaseEstimator(; f0_Hz=60, harmonic=1, amplitude_minimum=0.001)
        amplitude_minimum = signal_parameter(amplitude_minimum, "amplitude_minimum")
        if amplitude_minimum < 0
            throw(ArgumentError("amplitude_minimum must be nonnegative"))
        end
        return new(estimator_frequency(f0_Hz), estimator_harmonic(harmonic), amplitude_minimum)
    end
end

"""
    HarmonicRealImaginaryEstimator(; f0_Hz=60, harmonic=1)

θ = 2π harmonic f0_Hz t에서 Z′ = (u sin θ, u cos θ), Z(0) = 0을 적분한다.
t ≥ T = 1/f0_Hz [s]이면 (Re, Im) = 2 f0_Hz (Z(t) − Z(t − T))를 출력한다(모드 1).
t < T이면 두 출력은 0이다(모드 0). f0_Hz는 [Hz], 출력은 입력의 SI 단위다.
"""
struct HarmonicRealImaginaryEstimator <: HarmonicSignalEstimator
    f0_Hz::Float64
    harmonic::Int

    function HarmonicRealImaginaryEstimator(; f0_Hz=60, harmonic=1)
        return new(estimator_frequency(f0_Hz), estimator_harmonic(harmonic))
    end
end

function estimator_frequency(f0_Hz)
    frequency_Hz = signal_parameter(f0_Hz, "f0_Hz")
    if frequency_Hz <= 0
        throw(ArgumentError("f0_Hz must be positive"))
    end
    return frequency_Hz
end

function estimator_harmonic(harmonic)
    if !isa(harmonic, Real) || !isfinite(harmonic) || !isinteger(harmonic) ||
            harmonic <= 0 || harmonic > typemax(Int)
        throw(ArgumentError("harmonic must be a positive integer"))
    end
    return Int(harmonic)
end

n_inputs(::PeriodicSignalEstimator) = 1
n_outputs(::PeriodicSignalEstimator) = 1
n_outputs(::HarmonicSignalEstimator) = 2
n_states(block::PeriodicSignalEstimator) = n_outputs(block)
initial_state(block::PeriodicSignalEstimator) = zeros(n_states(block))
has_direct_feedthrough(::PeriodicSignalEstimator) = false
n_events(::PeriodicSignalEstimator) = 1
event_directions(::PeriodicSignalEstimator) = [1]
event_terminal(::PeriodicSignalEstimator) = [true]
records_history(::PeriodicSignalEstimator) = true
block_maximum_step_s(block::PeriodicSignalEstimator) = history_lookback_s(block)
history_lookback_s(block::PeriodicSignalEstimator) = 1 / block.f0_Hz
simulation_internal_state(::PeriodicSignalEstimator) = SignalHistoryMode(SignalHistory(), 0)

function derivatives!(dx, block::ConstantOffsetEstimator, x, u, t)
    dx[1] = u[1]
    return nothing
end

function derivatives!(dx, block::RMSEstimator, x, u, t)
    dx[1] = u[1]^2
    return nothing
end

function derivatives!(dx, block::HarmonicSignalEstimator, x, u, t)
    phase_rad = 2pi * block.harmonic * block.f0_Hz * t
    dx[1] = u[1] * sin(phase_rad)
    dx[2] = u[1] * cos(phase_rad)
    return nothing
end

function outputs!(y, block::PeriodicSignalEstimator, x, u, t)
    fill!(y, 0.0)
    return nothing
end

function estimator_output!(y, block::ConstantOffsetEstimator, x, past)
    y[1] = block.f0_Hz * (x[1] - past[1])
    return nothing
end

function estimator_output!(y, block::RMSEstimator, x, past)
    y[1] = sqrt(abs(block.f0_Hz * (x[1] - past[1])))
    return nothing
end

function estimator_output!(y, block::HarmonicAmplitudePhaseEstimator, x, past)
    real_component = block.f0_Hz * (x[1] - past[1])
    imaginary_component = block.f0_Hz * (x[2] - past[2])
    amplitude = 2 * sqrt(real_component^2 + imaginary_component^2)
    y[1] = amplitude
    y[2] = amplitude >= block.amplitude_minimum ? atan(imaginary_component, real_component) : 0.0
    return nothing
end

function estimator_output!(y, block::HarmonicRealImaginaryEstimator, x, past)
    y[1] = 2 * block.f0_Hz * (x[1] - past[1])
    y[2] = 2 * block.f0_Hz * (x[2] - past[2])
    return nothing
end

function simulation_output!(y, block::PeriodicSignalEstimator, x, u, t, mode, workspace)
    if mode.region == 0
        return outputs!(y, block, x, u, t)
    end
    past = lookup_history(mode.history, t - history_lookback_s(block))
    return estimator_output!(y, block, x, past)
end

function event_values!(g, block::PeriodicSignalEstimator, x, u, t, mode)
    g[1] = t - history_lookback_s(block)
    return nothing
end

function apply_event!(x, block::PeriodicSignalEstimator, u, t, index, mode)
    mode.region = 1
    return nothing
end

function refresh_mode!(mode, block::PeriodicSignalEstimator, x, u, t)
    mode.region = t < history_lookback_s(block) ? 0 : 1
    return nothing
end

function record_history!(mode, block::PeriodicSignalEstimator, x, u, t, new_segment)
    slopes = similar(x)
    derivatives!(slopes, block, x, u, t)
    return store_block_history!(mode.history, t, x, slopes, new_segment, history_lookback_s(block))
end
