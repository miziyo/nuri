# 작업 301: 파형 원천 모델 W1 (전압원 9개)과 W2 (전류원 8개)와 기준해를 만든다.
#
# 원천마다 저항 하나에 연결하고 저항 전압을 기록한다. 전압원은 1 Ω, 전류원은 2 Ω에 연결한다.
# 기준해는 블록 코드와 따로 쓴 파형 식이다 (SPICE 3 파형 정의). 전류원의 기준 전압은 v = 2 Ω · i다.
# W3은 펄스 전압원이 RC (1 kΩ, 1 µF)를 충전하는 모델이다. 기준해는 τ dv/dt = w(t) − v를 DOPRI5
# (rtol 1e-12)로 기록 시각 사이마다 푼다. 펄스의 꺾인 점 (1 ms의 배수)은 모두 기록 시각 (0.1 ms 간격)에 있다.
module ElectricalSourcesFixtures

using NuriNetwork
using NuriODE: BDF, DormandPrince, ODEProblem, solve_ode
using NuriSystem

export SOURCE_CASE_NAMES, SOURCE_STOP_S, source_case_system, source_reference_outputs, source_relative_error

const SOURCE_CASE_NAMES = ("W1", "W2", "W3")
const RC = (resistance_Ohm=1e3, capacitance_F=1e-6)
const SOURCE_STOP_S = 0.04

# 파형 매개변수 (전압원과 전류원이 함께 쓴다).
const DC_SINE = (dc=1.0, amplitude=2.0, frequency_Hz=50.0, phase_deg=30.0)
const PULSE = (initial=0.0, pulsed=5.0, delay_s=1e-3, rise_s=1e-3, fall_s=2e-3, width_s=3e-3, period_s=10e-3)
const PWL = (times_s=[0.0, 0.005, 0.01, 0.015], values=[0.0, 2.0, -1.0, 1.0])
const SPICE_SINE = (offset=0.5, amplitude=2.0, frequency_Hz=100.0, phase_rad=0.3, delay_s=2e-3, damping_1_s=50.0)
const EXPONENTIAL = (initial=0.0, pulsed=3.0, rise_delay_s=1e-3, rise_time_constant_s=2e-3, fall_delay_s=0.02,
    fall_time_constant_s=5e-3)
const SFFM = (offset=0.2, amplitude=1.0, carrier_frequency_Hz=200.0, modulation_index=2.0, signal_frequency_Hz=25.0)
const SPICE_DC = 1.5
const RAILS = (positive_V=15.0, negative_V=-12.0)

function voltage_sources()
    return (
        ElectricalVoltageSource(; dc_voltage_V=DC_SINE.dc, amplitude_V=DC_SINE.amplitude,
            frequency_Hz=DC_SINE.frequency_Hz, phase_deg=DC_SINE.phase_deg),
        PulseVoltageSource(; initial_V=PULSE.initial, pulsed_V=PULSE.pulsed, delay_s=PULSE.delay_s,
            rise_s=PULSE.rise_s, fall_s=PULSE.fall_s, width_s=PULSE.width_s, period_s=PULSE.period_s),
        PiecewiseLinearVoltageSource(; times_s=PWL.times_s, voltages_V=PWL.values, repeat=true),
        SineVoltageSource(; offset_V=SPICE_SINE.offset, amplitude_V=SPICE_SINE.amplitude,
            frequency_Hz=SPICE_SINE.frequency_Hz, phase_rad=SPICE_SINE.phase_rad, delay_s=SPICE_SINE.delay_s,
            damping_1_s=SPICE_SINE.damping_1_s),
        ExponentialVoltageSource(; initial_V=EXPONENTIAL.initial, pulsed_V=EXPONENTIAL.pulsed,
            rise_delay_s=EXPONENTIAL.rise_delay_s, rise_time_constant_s=EXPONENTIAL.rise_time_constant_s,
            fall_delay_s=EXPONENTIAL.fall_delay_s, fall_time_constant_s=EXPONENTIAL.fall_time_constant_s),
        SFFMVoltageSource(; offset_V=SFFM.offset, amplitude_V=SFFM.amplitude,
            carrier_frequency_Hz=SFFM.carrier_frequency_Hz, modulation_index=SFFM.modulation_index,
            signal_frequency_Hz=SFFM.signal_frequency_Hz),
        SpiceDCVoltageSource(; voltage_V=SPICE_DC),
    )
end

function current_sources()
    return (
        ElectricalCurrentSource(; dc_current_A=DC_SINE.dc, amplitude_A=DC_SINE.amplitude,
            frequency_Hz=DC_SINE.frequency_Hz, phase_deg=DC_SINE.phase_deg),
        PulseCurrentSource(; initial_A=PULSE.initial, pulsed_A=PULSE.pulsed, delay_s=PULSE.delay_s,
            rise_s=PULSE.rise_s, fall_s=PULSE.fall_s, width_s=PULSE.width_s, period_s=PULSE.period_s),
        PiecewiseLinearCurrentSource(; times_s=PWL.times_s, currents_A=PWL.values, repeat=true),
        SineCurrentSource(; offset_A=SPICE_SINE.offset, amplitude_A=SPICE_SINE.amplitude,
            frequency_Hz=SPICE_SINE.frequency_Hz, phase_rad=SPICE_SINE.phase_rad, delay_s=SPICE_SINE.delay_s,
            damping_1_s=SPICE_SINE.damping_1_s),
        ExponentialCurrentSource(; initial_A=EXPONENTIAL.initial, pulsed_A=EXPONENTIAL.pulsed,
            rise_delay_s=EXPONENTIAL.rise_delay_s, rise_time_constant_s=EXPONENTIAL.rise_time_constant_s,
            fall_delay_s=EXPONENTIAL.fall_delay_s, fall_time_constant_s=EXPONENTIAL.fall_time_constant_s),
        SFFMCurrentSource(; offset_A=SFFM.offset, amplitude_A=SFFM.amplitude,
            carrier_frequency_Hz=SFFM.carrier_frequency_Hz, modulation_index=SFFM.modulation_index,
            signal_frequency_Hz=SFFM.signal_frequency_Hz),
        SpiceDCCurrentSource(; current_A=SPICE_DC),
    )
end

"""
    source_case_system(name)

W1은 전압원 7개와 공급 레일 2개, W2는 전류원 7개, W3은 펄스 RC의 BlockSystem이다. 회로망 블록 이름은 "net"이다.
"""
function source_case_system(name)
    network = PhysicalNetwork()
    if name == "W1"
        for (k, source) in enumerate(voltage_sources())
            add_component!(network, "source$k", source, "n$k", "ground")
            add_component!(network, "load$k", Resistor(; resistance_Ohm=1.0), "n$k", "ground")
            add_component!(network, "sensor$k", VoltageSensor(), "n$k", "ground")
        end
        add_component!(network, "positive", PositiveSupplyRail(; voltage_V=RAILS.positive_V), "p")
        add_component!(network, "positive_load", Resistor(; resistance_Ohm=10.0), "p", "ground")
        add_component!(network, "positive_sensor", VoltageSensor(), "p", "ground")
        add_component!(network, "negative", NegativeSupplyRail(; voltage_V=RAILS.negative_V), "m")
        add_component!(network, "negative_load", Resistor(; resistance_Ohm=10.0), "m", "ground")
        add_component!(network, "negative_sensor", VoltageSensor(), "m", "ground")
    elseif name == "W2"
        for (k, source) in enumerate(current_sources())
            # 전류원은 + 포트 (n_k)로 전류를 공급한다.
            add_component!(network, "source$k", source, "n$k", "ground")
            add_component!(network, "load$k", Resistor(; resistance_Ohm=2.0), "n$k", "ground")
            add_component!(network, "sensor$k", VoltageSensor(), "n$k", "ground")
        end
    elseif name == "W3"
        add_component!(network, "source", voltage_sources()[2], "s", "ground")
        add_component!(network, "resistor", Resistor(; resistance_Ohm=RC.resistance_Ohm), "s", "c")
        add_component!(network, "capacitor", Capacitor(; capacitance_F=RC.capacitance_F, series_resistance_Ohm=0),
            "c", "ground")
        add_component!(network, "sensor", VoltageSensor(), "c", "ground")
    else
        throw(ArgumentError("unknown case $name"))
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 아래 파형 식은 SPICE 3 정의를 블록 코드와 따로 쓴 것이다.
function reference_dc_sine(t)
    return DC_SINE.dc + DC_SINE.amplitude * sin(2pi * DC_SINE.frequency_Hz * t + deg2rad(DC_SINE.phase_deg))
end

function reference_pulse(t)
    if t < PULSE.delay_s
        return PULSE.initial
    end
    phase_s = rem(t - PULSE.delay_s, PULSE.period_s)
    rise_end_s = PULSE.rise_s
    width_end_s = rise_end_s + PULSE.width_s
    fall_end_s = width_end_s + PULSE.fall_s
    if phase_s < rise_end_s
        return PULSE.initial + (PULSE.pulsed - PULSE.initial) * phase_s / PULSE.rise_s
    elseif phase_s < width_end_s
        return PULSE.pulsed
    elseif phase_s < fall_end_s
        return PULSE.pulsed + (PULSE.initial - PULSE.pulsed) * (phase_s - width_end_s) / PULSE.fall_s
    end
    return PULSE.initial
end

function reference_pwl(t)
    period_s = PWL.times_s[end] - PWL.times_s[1]
    local_s = t > PWL.times_s[end] ? rem(t - PWL.times_s[1], period_s) : t
    for k in 1:(length(PWL.times_s) - 1)
        if local_s <= PWL.times_s[k + 1]
            fraction = (local_s - PWL.times_s[k]) / (PWL.times_s[k + 1] - PWL.times_s[k])
            return PWL.values[k] + fraction * (PWL.values[k + 1] - PWL.values[k])
        end
    end
    return PWL.values[end]
end

function reference_spice_sine(t)
    if t < SPICE_SINE.delay_s
        return SPICE_SINE.offset + SPICE_SINE.amplitude * sin(SPICE_SINE.phase_rad)
    end
    elapsed_s = t - SPICE_SINE.delay_s
    angle_rad = 2pi * SPICE_SINE.frequency_Hz * elapsed_s + SPICE_SINE.phase_rad
    return SPICE_SINE.offset + SPICE_SINE.amplitude * exp(-SPICE_SINE.damping_1_s * elapsed_s) * sin(angle_rad)
end

function reference_exponential(t)
    value = EXPONENTIAL.initial
    step = EXPONENTIAL.pulsed - EXPONENTIAL.initial
    if t >= EXPONENTIAL.rise_delay_s
        value += step * (1 - exp(-(t - EXPONENTIAL.rise_delay_s) / EXPONENTIAL.rise_time_constant_s))
    end
    if t >= EXPONENTIAL.fall_delay_s
        value -= step * (1 - exp(-(t - EXPONENTIAL.fall_delay_s) / EXPONENTIAL.fall_time_constant_s))
    end
    return value
end

function reference_sffm(t)
    modulation = SFFM.modulation_index * sin(2pi * SFFM.signal_frequency_Hz * t)
    return SFFM.offset + SFFM.amplitude * sin(2pi * SFFM.carrier_frequency_Hz * t + modulation)
end

const REFERENCE_WAVEFORMS = (reference_dc_sine, reference_pulse, reference_pwl, reference_spice_sine,
    reference_exponential, reference_sffm, t -> SPICE_DC)

function rc_pulse_voltages(times_s)
    time_constant_s = RC.resistance_Ohm * RC.capacitance_F
    function rhs!(dx, x, t)
        dx[1] = (reference_pulse(t) - x[1]) / time_constant_s
        return nothing
    end
    method = DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
    voltages_V = zeros(length(times_s))
    state = [0.0]
    for k in 2:length(times_s)
        problem = ODEProblem(rhs!, state, (times_s[k - 1], times_s[k]))
        state = solve_ode(problem, method).x[:, end]
        voltages_V[k] = state[1]
    end
    return voltages_V
end

"""
    source_reference_outputs(name, times_s)

기준 출력 행렬 (행 = 센서, 열 = 시각)을 돌려준다.
"""
function source_reference_outputs(name, times_s)
    if name == "W1"
        rows = [map(waveform, times_s) for waveform in REFERENCE_WAVEFORMS]
        push!(rows, fill(RAILS.positive_V, length(times_s)))
        push!(rows, fill(RAILS.negative_V, length(times_s)))
    elseif name == "W2"
        rows = [2.0 .* map(waveform, times_s) for waveform in REFERENCE_WAVEFORMS]
    elseif name == "W3"
        rows = [rc_pulse_voltages(times_s)]
    else
        throw(ArgumentError("unknown case $name"))
    end
    return permutedims(reduce(hcat, rows))
end

function source_relative_error(result, reference)
    worst = 0.0
    for row in 1:size(reference, 1)
        scale = max(1.0, maximum(abs, reference[row, :]))
        worst = max(worst, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
