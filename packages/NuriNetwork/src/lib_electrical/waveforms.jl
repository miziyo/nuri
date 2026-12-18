# 원천 블록이 쓰는 시간 파형 (일정, 사인, 펄스, 구간 선형, 지수, SFFM)과 그 시간 미분을 정의한다.

"""
    Waveform

시각 t [s]의 값 w(t)와 미분 dw/dt를 주는 파형이다. `waveform_value(w, t)`와 `waveform_rate(w, t)`를 쓴다.
단위는 원천이 정한다 (전압원은 V, 전류원은 A).
"""
abstract type Waveform end

"""
    ConstantWaveform(value)

w(t) = value다.
"""
struct ConstantWaveform <: Waveform
    value::Float64
end

waveform_value(waveform::ConstantWaveform, time_s) = waveform.value
waveform_rate(::ConstantWaveform, time_s) = 0.0

"""
    SineWaveform(; offset=0, amplitude=1, frequency_Hz=60, phase_rad=0, delay_s=0, damping_1_s=0)

SPICE SIN 파형이다. t < t_d이면 w = w₀ + A sin(φ)이고,
t ≥ t_d이면 w = w₀ + A e^(−θ (t − t_d)) sin(2π f (t − t_d) + φ)다.
w₀는 offset, A는 amplitude, f [Hz] > 0, φ [rad], t_d [s] ≥ 0, θ [1/s] ≥ 0이다.
"""
struct SineWaveform <: Waveform
    offset::Float64
    amplitude::Float64
    angular_frequency_rad_s::Float64
    phase_rad::Float64
    delay_s::Float64
    damping_1_s::Float64

    function SineWaveform(; offset=0, amplitude=1, frequency_Hz=60, phase_rad=0, delay_s=0, damping_1_s=0)
        offset = finite_electrical_parameter(offset, :offset)
        amplitude = finite_electrical_parameter(amplitude, :amplitude)
        frequency_Hz = positive_electrical_parameter(frequency_Hz, :frequency_Hz)
        phase_rad = finite_electrical_parameter(phase_rad, :phase_rad)
        delay_s = ee_nonnegative_parameter(delay_s, :delay_s)
        damping_1_s = ee_nonnegative_parameter(damping_1_s, :damping_1_s)
        return new(offset, amplitude, 2pi * frequency_Hz, phase_rad, delay_s, damping_1_s)
    end
end

"""
    waveform_value(waveform, time_s)

파형의 시각 t [s] 값 u(t)다. SIN 파형은 u = u₀ + A e^{−θ (t − t_d)} sin(ω (t − t_d) + φ) (t < t_d이면 t = t_d로 둔다)이고,
다른 파형은 각 타입 정의의 식을 따른다.
"""
function waveform_value(waveform::SineWaveform, time_s)
    elapsed_s = max(time_s - waveform.delay_s, 0.0)
    envelope = exp(-waveform.damping_1_s * elapsed_s)
    angle_rad = waveform.angular_frequency_rad_s * elapsed_s + waveform.phase_rad
    return waveform.offset + waveform.amplitude * envelope * sin(angle_rad)
end

"""
    waveform_rate(waveform, time_s)

파형의 시간 미분 du/dt [1/s]다. SIN 파형은 t < t_d이면 0, 아니면
du/dt = A e^{−θ τ} (ω cos(ω τ + φ) − θ sin(ω τ + φ)), τ = t − t_d다.
"""
function waveform_rate(waveform::SineWaveform, time_s)
    if time_s < waveform.delay_s
        return 0.0
    end
    elapsed_s = time_s - waveform.delay_s
    envelope = exp(-waveform.damping_1_s * elapsed_s)
    angle_rad = waveform.angular_frequency_rad_s * elapsed_s + waveform.phase_rad
    # d/dt [e^(−θτ) sin(ωτ + φ)] = e^(−θτ) (ω cos − θ sin).
    oscillation = waveform.angular_frequency_rad_s * cos(angle_rad) - waveform.damping_1_s * sin(angle_rad)
    return waveform.amplitude * envelope * oscillation
end

"""
    PulseWaveform(; initial=0, pulsed=1, delay_s=0, rise_s=1e-6, fall_s=1e-6, width_s=1e-3, period_s=2e-3)

SPICE PULSE 파형이다. t < t_d이면 w = w₁이다. τ = (t − t_d) mod T에서
τ < t_r이면 w₁에서 w₂로 직선, τ < t_r + t_w이면 w₂, τ < t_r + t_w + t_f이면 w₂에서 w₁로 직선, 그 밖에는 w₁이다.
t_r, t_f [s] > 0, t_w [s] ≥ 0, T ≥ t_r + t_w + t_f [s]다.
"""
struct PulseWaveform <: Waveform
    initial::Float64
    pulsed::Float64
    delay_s::Float64
    rise_s::Float64
    fall_s::Float64
    width_s::Float64
    period_s::Float64

    function PulseWaveform(; initial=0, pulsed=1, delay_s=0, rise_s=1e-6, fall_s=1e-6, width_s=1e-3, period_s=2e-3)
        initial = finite_electrical_parameter(initial, :initial)
        pulsed = finite_electrical_parameter(pulsed, :pulsed)
        delay_s = ee_nonnegative_parameter(delay_s, :delay_s)
        rise_s = positive_electrical_parameter(rise_s, :rise_s)
        fall_s = positive_electrical_parameter(fall_s, :fall_s)
        width_s = ee_nonnegative_parameter(width_s, :width_s)
        period_s = positive_electrical_parameter(period_s, :period_s)
        if period_s < rise_s + width_s + fall_s
            throw(ArgumentError("period_s must be at least rise_s + width_s + fall_s"))
        end
        return new(initial, pulsed, delay_s, rise_s, fall_s, width_s, period_s)
    end
end

# 펄스의 (값, 기울기)를 함께 구한다.
function pulse_value_rate(waveform::PulseWaveform, time_s)
    if time_s < waveform.delay_s
        return waveform.initial, 0.0
    end
    phase_s = mod(time_s - waveform.delay_s, waveform.period_s)
    step = waveform.pulsed - waveform.initial
    if phase_s < waveform.rise_s
        rise_rate = step / waveform.rise_s
        return waveform.initial + rise_rate * phase_s, rise_rate
    end
    phase_s -= waveform.rise_s
    if phase_s < waveform.width_s
        return waveform.pulsed, 0.0
    end
    phase_s -= waveform.width_s
    if phase_s < waveform.fall_s
        fall_rate = -step / waveform.fall_s
        return waveform.pulsed + fall_rate * phase_s, fall_rate
    end
    return waveform.initial, 0.0
end

waveform_value(waveform::PulseWaveform, time_s) = pulse_value_rate(waveform, time_s)[1]
waveform_rate(waveform::PulseWaveform, time_s) = pulse_value_rate(waveform, time_s)[2]

"""
    PiecewiseLinearWaveform(times_s, values; repeat=false)

점 (tₖ, wₖ)를 직선으로 잇는다. t < t₁이면 w₁, t > t_N이면 w_N이다.
repeat가 참이면 t_N 뒤에 [t₁, t_N] 구간을 되풀이한다 (주기 t_N − t₁). 시각은 증가해야 한다.
"""
struct PiecewiseLinearWaveform <: Waveform
    times_s::Vector{Float64}
    values::Vector{Float64}
    repeat::Bool

    function PiecewiseLinearWaveform(times_s, values; repeat=false)
        times = Float64.(collect(times_s))
        samples = Float64.(collect(values))
        if length(times) < 2 || length(times) != length(samples)
            throw(ArgumentError("times_s and values must have the same length of at least 2"))
        end
        if !all(isfinite, times) || !all(isfinite, samples)
            throw(ArgumentError("times_s and values must be finite"))
        end
        for k in 2:length(times)
            if times[k] <= times[k - 1]
                throw(ArgumentError("times_s must be strictly increasing"))
            end
        end
        return new(times, samples, Bool(repeat))
    end
end

function piecewise_value_rate(waveform::PiecewiseLinearWaveform, time_s)
    first_s = first(waveform.times_s)
    last_s = last(waveform.times_s)
    local_s = time_s
    if waveform.repeat && time_s > last_s
        local_s = first_s + mod(time_s - first_s, last_s - first_s)
    end
    if local_s <= first_s
        return first(waveform.values), 0.0
    end
    if local_s >= last_s
        return last(waveform.values), 0.0
    end
    # tₖ ≤ t < tₖ₊₁인 구간을 찾는다.
    k = searchsortedlast(waveform.times_s, local_s)
    span_s = waveform.times_s[k + 1] - waveform.times_s[k]
    slope = (waveform.values[k + 1] - waveform.values[k]) / span_s
    return waveform.values[k] + slope * (local_s - waveform.times_s[k]), slope
end

waveform_value(waveform::PiecewiseLinearWaveform, time_s) = piecewise_value_rate(waveform, time_s)[1]
waveform_rate(waveform::PiecewiseLinearWaveform, time_s) = piecewise_value_rate(waveform, time_s)[2]

"""
    ExponentialWaveform(; initial=0, pulsed=1, rise_delay_s=0, rise_time_constant_s=1e-3,
                        fall_delay_s=5e-3, fall_time_constant_s=1e-3)

SPICE EXP 파형이다. t < t_d1이면 w = w₁,
t_d1 ≤ t < t_d2이면 w = w₁ + (w₂ − w₁)(1 − e^(−(t − t_d1)/τ₁)),
t ≥ t_d2이면 위 값에 (w₁ − w₂)(1 − e^(−(t − t_d2)/τ₂))를 더한다. t_d2 > t_d1이다.
"""
struct ExponentialWaveform <: Waveform
    initial::Float64
    pulsed::Float64
    rise_delay_s::Float64
    rise_time_constant_s::Float64
    fall_delay_s::Float64
    fall_time_constant_s::Float64

    function ExponentialWaveform(; initial=0, pulsed=1, rise_delay_s=0, rise_time_constant_s=1e-3,
                                 fall_delay_s=5e-3, fall_time_constant_s=1e-3)
        initial = finite_electrical_parameter(initial, :initial)
        pulsed = finite_electrical_parameter(pulsed, :pulsed)
        rise_delay_s = ee_nonnegative_parameter(rise_delay_s, :rise_delay_s)
        rise_time_constant_s = positive_electrical_parameter(rise_time_constant_s, :rise_time_constant_s)
        fall_delay_s = finite_electrical_parameter(fall_delay_s, :fall_delay_s)
        fall_time_constant_s = positive_electrical_parameter(fall_time_constant_s, :fall_time_constant_s)
        if fall_delay_s <= rise_delay_s
            throw(ArgumentError("fall_delay_s must exceed rise_delay_s"))
        end
        return new(initial, pulsed, rise_delay_s, rise_time_constant_s, fall_delay_s, fall_time_constant_s)
    end
end

function exponential_value_rate(waveform::ExponentialWaveform, time_s)
    if time_s < waveform.rise_delay_s
        return waveform.initial, 0.0
    end
    step = waveform.pulsed - waveform.initial
    rise_decay = exp(-(time_s - waveform.rise_delay_s) / waveform.rise_time_constant_s)
    value = waveform.initial + step * (1 - rise_decay)
    rate = step * rise_decay / waveform.rise_time_constant_s
    if time_s >= waveform.fall_delay_s
        fall_decay = exp(-(time_s - waveform.fall_delay_s) / waveform.fall_time_constant_s)
        value -= step * (1 - fall_decay)
        rate -= step * fall_decay / waveform.fall_time_constant_s
    end
    return value, rate
end

waveform_value(waveform::ExponentialWaveform, time_s) = exponential_value_rate(waveform, time_s)[1]
waveform_rate(waveform::ExponentialWaveform, time_s) = exponential_value_rate(waveform, time_s)[2]

"""
    SFFMWaveform(; offset=0, amplitude=1, carrier_frequency_Hz=1e3, modulation_index=1, signal_frequency_Hz=100)

SPICE SFFM (단일 주파수 FM) 파형 w = w₀ + A sin(2π f_c t + m sin(2π f_s t))다.
"""
struct SFFMWaveform <: Waveform
    offset::Float64
    amplitude::Float64
    carrier_rad_s::Float64
    modulation_index::Float64
    signal_rad_s::Float64

    function SFFMWaveform(; offset=0, amplitude=1, carrier_frequency_Hz=1e3, modulation_index=1, signal_frequency_Hz=100)
        offset = finite_electrical_parameter(offset, :offset)
        amplitude = finite_electrical_parameter(amplitude, :amplitude)
        carrier_frequency_Hz = positive_electrical_parameter(carrier_frequency_Hz, :carrier_frequency_Hz)
        modulation_index = finite_electrical_parameter(modulation_index, :modulation_index)
        signal_frequency_Hz = positive_electrical_parameter(signal_frequency_Hz, :signal_frequency_Hz)
        return new(offset, amplitude, 2pi * carrier_frequency_Hz, modulation_index, 2pi * signal_frequency_Hz)
    end
end

function waveform_value(waveform::SFFMWaveform, time_s)
    angle_rad = waveform.carrier_rad_s * time_s + waveform.modulation_index * sin(waveform.signal_rad_s * time_s)
    return waveform.offset + waveform.amplitude * sin(angle_rad)
end

function waveform_rate(waveform::SFFMWaveform, time_s)
    angle_rad = waveform.carrier_rad_s * time_s + waveform.modulation_index * sin(waveform.signal_rad_s * time_s)
    angle_rate = waveform.carrier_rad_s + waveform.modulation_index * waveform.signal_rad_s * cos(waveform.signal_rad_s * time_s)
    return waveform.amplitude * cos(angle_rad) * angle_rate
end

"""
    SumWaveform(first, second)

두 파형의 합 w = w_a + w_b다 (예: Electrical Voltage Source의 직류 + 교류).
"""
struct SumWaveform{A <: Waveform, B <: Waveform} <: Waveform
    first::A
    second::B
end

waveform_value(waveform::SumWaveform, time_s) = waveform_value(waveform.first, time_s) + waveform_value(waveform.second, time_s)
waveform_rate(waveform::SumWaveform, time_s) = waveform_rate(waveform.first, time_s) + waveform_rate(waveform.second, time_s)
