# 시간 파형을 따르는 전압원·전류원과 공급 레일 (Simscape Electrical Sources, SPICE Sources)을 조립한다.

"""
    WaveformVoltageSource(waveform)

포트 순서는 (+, −)다. 단자 전압 e₊ − e₋ = w(t) [V]를 유지한다. 내부 미지수는 + 포트로 들어가는 전류 [A]다.
포트를 하나만 연결하면 − 포트는 기준 절점이다 (공급 레일).
"""
struct WaveformVoltageSource{W <: Waveform} <: Component
    waveform::W
end

port_domains(::WaveformVoltageSource) = (Electrical, Electrical)
component_internals(::WaveformVoltageSource) = 1

@inline function evaluate!(residual, jacobian, component::WaveformVoltageSource, view, point, mode)
    voltage_V = waveform_value(component.waveform, point.t)
    return evaluate_across_source!(residual, jacobian, view, point, voltage_V)
end

@inline function time_derivative!(rate, component::WaveformVoltageSource, view, point, mode)
    # 잔차 e₊ − e₋ − w(t)의 시간 편미분은 −dw/dt다.
    return add_equation!(rate, view, 1, -waveform_rate(component.waveform, point.t))
end

"""
    WaveformCurrentSource(waveform)

포트 순서는 (+, −)다. + 포트로 전류 w(t) [A]를 공급한다. 부품 흐름량은 q = −w(t)다.
"""
struct WaveformCurrentSource{W <: Waveform} <: Component
    waveform::W
end

port_domains(::WaveformCurrentSource) = (Electrical, Electrical)

@inline function evaluate!(residual, jacobian, component::WaveformCurrentSource, view, point, mode)
    return evaluate_through_source!(residual, view, -waveform_value(component.waveform, point.t))
end

@inline function time_derivative!(rate, component::WaveformCurrentSource, view, point, mode)
    return evaluate_through_source!(rate, view, -waveform_rate(component.waveform, point.t))
end

# 병렬 도전 경로가 있는 SPICE 전류원만 쓴다. 기존 전류원에는 전도 항이 없다.
struct ShuntedWaveformCurrentSource{W <: Waveform} <: Component
    waveform::W
    minimum_conductance_S::Float64
end

function waveform_current(waveform, minimum_conductance)
    if Bool(minimum_conductance)
        return ShuntedWaveformCurrentSource(waveform, 1e-12)
    end
    return WaveformCurrentSource(waveform)
end

port_domains(::ShuntedWaveformCurrentSource) = (Electrical, Electrical)

function with_domain_parameters(component::ShuntedWaveformCurrentSource, port_parameters)
    environment = ee_port_environment(port_parameters)
    if environment === nothing
        return component
    end
    return ShuntedWaveformCurrentSource(component.waveform, environment.minimum_conductance_S)
end

@inline function evaluate!(residual, jacobian, component::ShuntedWaveformCurrentSource, view, point, mode)
    # + 단자로 들어가는 전류는 GMIN·(v₊ − v₋) − w(t)다.
    current_A = waveform_value(component.waveform, point.t)
    return evaluate_dissipator!(residual, jacobian, view, point, component.minimum_conductance_S, -current_A)
end

@inline function time_derivative!(rate, component::ShuntedWaveformCurrentSource, view, point, mode)
    # GMIN은 상수이므로 시간 편미분에는 파형만 남는다.
    return evaluate_through_source!(rate, view, -waveform_rate(component.waveform, point.t))
end

"""
    SupplyRail(; voltage_V=15)

포트는 하나 (+)다. 그 절점의 전압을 기준 절점에 대해 voltage_V [V]로 유지한다.
Positive Supply Rail은 V > 0, Negative Supply Rail은 V < 0으로 쓴다.
"""
struct SupplyRail <: Component
    voltage_V::Float64

    function SupplyRail(; voltage_V=15)
        return new(finite_electrical_parameter(voltage_V, :voltage_V))
    end
end

port_domains(::SupplyRail) = (Electrical,)
component_internals(::SupplyRail) = 1

@inline function evaluate!(residual, jacobian, component::SupplyRail, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, component.voltage_V)
end

"""
    PositiveSupplyRail(; voltage_V=15)

`SupplyRail`이며 V [V] > 0이다.
"""
function PositiveSupplyRail(; voltage_V=15)
    if voltage_V <= 0
        throw(ArgumentError("voltage_V must be positive"))
    end
    return SupplyRail(; voltage_V)
end

"""
    NegativeSupplyRail(; voltage_V=-15)

`SupplyRail`이며 V [V] < 0이다.
"""
function NegativeSupplyRail(; voltage_V=-15)
    if voltage_V >= 0
        throw(ArgumentError("voltage_V must be negative"))
    end
    return SupplyRail(; voltage_V)
end

# Electrical Voltage Source와 Current Source의 파형: w = w_dc + A sin(2π f t + φ).
function dc_plus_sine_waveform(dc_value, amplitude, frequency_Hz, phase_deg)
    sine = SineWaveform(; amplitude, frequency_Hz, phase_rad=deg2rad(phase_deg))
    return SumWaveform(ConstantWaveform(finite_electrical_parameter(dc_value, :dc_value)), sine)
end

"""
    ElectricalVoltageSource(; dc_voltage_V=0, amplitude_V=0, frequency_Hz=60, phase_deg=0)

Simscape Electrical Voltage Source다. v = V_dc + A sin(2π f t + φ) [V]를 유지하는 `WaveformVoltageSource`다.
"""
function ElectricalVoltageSource(; dc_voltage_V=0, amplitude_V=0, frequency_Hz=60, phase_deg=0)
    return WaveformVoltageSource(dc_plus_sine_waveform(dc_voltage_V, amplitude_V, frequency_Hz, phase_deg))
end

"""
    ElectricalCurrentSource(; dc_current_A=0, amplitude_A=0, frequency_Hz=60, phase_deg=0)

Simscape Electrical Current Source다. + 포트로 i = I_dc + A sin(2π f t + φ) [A]를 공급한다.
"""
function ElectricalCurrentSource(; dc_current_A=0, amplitude_A=0, frequency_Hz=60, phase_deg=0)
    return WaveformCurrentSource(dc_plus_sine_waveform(dc_current_A, amplitude_A, frequency_Hz, phase_deg))
end

"""
    PulseVoltageSource(; initial_V=0, pulsed_V=1, delay_s=0, rise_s=1e-6, fall_s=1e-6, width_s=1e-3, period_s=2e-3)

`PulseWaveform`을 따르는 전압원이다 (Pulse Voltage Source, SPICE Pulse Voltage Source).
"""
function PulseVoltageSource(; initial_V=0, pulsed_V=1, delay_s=0, rise_s=1e-6, fall_s=1e-6, width_s=1e-3, period_s=2e-3)
    pulse = PulseWaveform(; initial=initial_V, pulsed=pulsed_V, delay_s, rise_s, fall_s, width_s, period_s)
    return WaveformVoltageSource(pulse)
end

"""
    PulseCurrentSource(; initial_A=0, pulsed_A=1, delay_s=0, rise_s=1e-6, fall_s=1e-6, width_s=1e-3, period_s=2e-3, minimum_conductance=false)

`PulseWaveform`을 따르는 전류원이다 (Pulse Current Source, SPICE Pulse Current Source).
`minimum_conductance=true`이면 전류는 w(t) − GMIN·v다. 같은 회로 환경의 GMIN [S]을 쓴다.
"""
function PulseCurrentSource(; initial_A=0, pulsed_A=1, delay_s=0, rise_s=1e-6, fall_s=1e-6, width_s=1e-3, period_s=2e-3, minimum_conductance=false)
    pulse = PulseWaveform(; initial=initial_A, pulsed=pulsed_A, delay_s, rise_s, fall_s, width_s, period_s)
    return waveform_current(pulse, minimum_conductance)
end

"""
    PiecewiseLinearVoltageSource(; times_s=[0, 1], voltages_V=[0, 1], repeat=false, linear_extrapolation=false)

점 (tₖ, vₖ)를 직선으로 잇는 전압원이다 (`PiecewiseLinearWaveform`).
"""
function PiecewiseLinearVoltageSource(; times_s=[0, 1], voltages_V=[0, 1], repeat=false, linear_extrapolation=false)
    return WaveformVoltageSource(PiecewiseLinearWaveform(times_s, voltages_V; repeat, linear_extrapolation))
end

"""
    PiecewiseLinearCurrentSource(; times_s=[0, 1], currents_A=[0, 1], repeat=false, linear_extrapolation=false, minimum_conductance=false)

점 (tₖ, iₖ)를 직선으로 잇는 전류원이다 (`PiecewiseLinearWaveform`).
`minimum_conductance=true`이면 전류는 w(t) − GMIN·v다. 같은 회로 환경의 GMIN [S]을 쓴다.
"""
function PiecewiseLinearCurrentSource(; times_s=[0, 1], currents_A=[0, 1], repeat=false, linear_extrapolation=false, minimum_conductance=false)
    waveform = PiecewiseLinearWaveform(times_s, currents_A; repeat, linear_extrapolation)
    return waveform_current(waveform, minimum_conductance)
end

"""
    SineVoltageSource(; offset_V=0, amplitude_V=1, frequency_Hz=60, phase_rad=0, delay_s=0, damping_1_s=0)

SPICE Sinusoidal Voltage Source다 (`SineWaveform`).
"""
function SineVoltageSource(; offset_V=0, amplitude_V=1, frequency_Hz=60, phase_rad=0, delay_s=0, damping_1_s=0)
    sine = SineWaveform(; offset=offset_V, amplitude=amplitude_V, frequency_Hz, phase_rad, delay_s, damping_1_s)
    return WaveformVoltageSource(sine)
end

"""
    SineCurrentSource(; offset_A=0, amplitude_A=1, frequency_Hz=60, phase_rad=0, delay_s=0, damping_1_s=0, minimum_conductance=false)

SPICE Sinusoidal Current Source다 (`SineWaveform`).
`minimum_conductance=true`이면 전류는 w(t) − GMIN·v다. 같은 회로 환경의 GMIN [S]을 쓴다.
"""
function SineCurrentSource(; offset_A=0, amplitude_A=1, frequency_Hz=60, phase_rad=0, delay_s=0, damping_1_s=0, minimum_conductance=false)
    sine = SineWaveform(; offset=offset_A, amplitude=amplitude_A, frequency_Hz, phase_rad, delay_s, damping_1_s)
    return waveform_current(sine, minimum_conductance)
end

"""
    ExponentialVoltageSource(; initial_V=0, pulsed_V=1, rise_delay_s=0, rise_time_constant_s=1e-3,
                             fall_delay_s=5e-3, fall_time_constant_s=1e-3)

SPICE Exponential Voltage Source다 (`ExponentialWaveform`).
"""
function ExponentialVoltageSource(; initial_V=0, pulsed_V=1, rise_delay_s=0, rise_time_constant_s=1e-3,
                                  fall_delay_s=5e-3, fall_time_constant_s=1e-3)
    waveform = ExponentialWaveform(; initial=initial_V, pulsed=pulsed_V, rise_delay_s, rise_time_constant_s,
        fall_delay_s, fall_time_constant_s)
    return WaveformVoltageSource(waveform)
end

"""
    ExponentialCurrentSource(; initial_A=0, pulsed_A=1, rise_delay_s=0, rise_time_constant_s=1e-3,
                             fall_delay_s=5e-3, fall_time_constant_s=1e-3, minimum_conductance=false)

SPICE Exponential Current Source다 (`ExponentialWaveform`).
`minimum_conductance=true`이면 전류는 w(t) − GMIN·v다. 같은 회로 환경의 GMIN [S]을 쓴다.
"""
function ExponentialCurrentSource(; initial_A=0, pulsed_A=1, rise_delay_s=0, rise_time_constant_s=1e-3,
                                  fall_delay_s=5e-3, fall_time_constant_s=1e-3, minimum_conductance=false)
    waveform = ExponentialWaveform(; initial=initial_A, pulsed=pulsed_A, rise_delay_s, rise_time_constant_s,
        fall_delay_s, fall_time_constant_s)
    return waveform_current(waveform, minimum_conductance)
end

"""
    SFFMVoltageSource(; offset_V=0, amplitude_V=1, carrier_frequency_Hz=1e3, modulation_index=1, signal_frequency_Hz=100)

SPICE SFFM Voltage Source다 (`SFFMWaveform`).
"""
function SFFMVoltageSource(; offset_V=0, amplitude_V=1, carrier_frequency_Hz=1e3, modulation_index=1,
                           signal_frequency_Hz=100)
    waveform = SFFMWaveform(; offset=offset_V, amplitude=amplitude_V, carrier_frequency_Hz, modulation_index,
        signal_frequency_Hz)
    return WaveformVoltageSource(waveform)
end

"""
    SFFMCurrentSource(; offset_A=0, amplitude_A=1, carrier_frequency_Hz=1e3, modulation_index=1, signal_frequency_Hz=100, minimum_conductance=false)

SPICE SFFM Current Source다 (`SFFMWaveform`).
`minimum_conductance=true`이면 전류는 w(t) − GMIN·v다. 같은 회로 환경의 GMIN [S]을 쓴다.
"""
function SFFMCurrentSource(; offset_A=0, amplitude_A=1, carrier_frequency_Hz=1e3, modulation_index=1,
                           signal_frequency_Hz=100, minimum_conductance=false)
    waveform = SFFMWaveform(; offset=offset_A, amplitude=amplitude_A, carrier_frequency_Hz, modulation_index,
        signal_frequency_Hz)
    return waveform_current(waveform, minimum_conductance)
end

"""
    SpiceDCVoltageSource(; voltage_V=0)

SPICE DC Voltage Source다. v = V [V] (`ConstantWaveform`).
"""
SpiceDCVoltageSource(; voltage_V=0) = WaveformVoltageSource(ConstantWaveform(finite_electrical_parameter(voltage_V, :voltage_V)))

"""
    SpiceDCCurrentSource(; current_A=0, minimum_conductance=false, GMIN=1e-12)

SPICE DC Current Source다. + 포트로 I [A]를 공급한다 (`ConstantWaveform`). `minimum_conductance = true`면 전원에
GMIN [S]을 병렬로 단 `SpiceDCCurrentSourceGMIN`을 돌려준다 (Simscape 기본은 켜짐, Nuri 기본은 예전처럼 꺼짐).
"""
SpiceDCCurrentSource(; keywords...) = spice_dc_current_source(values(keywords); keywords...)

# `SpiceDCCurrentSource`의 본체다. `given`은 사용자가 준 키워드 모음이다.
function spice_dc_current_source(given::NamedTuple; current_A=0, minimum_conductance=false, GMIN=1e-12)
    current = finite_electrical_parameter(current_A, :current_A)
    if Bool(minimum_conductance)
        return SpiceDCCurrentSourceGMIN(current, ee_nonnegative_parameter(GMIN, :GMIN), given)
    end
    return WaveformCurrentSource(ConstantWaveform(current))
end

"""
    SpiceDCCurrentSourceGMIN

GMIN을 병렬로 단 SPICE DC 전류원이다. 포트 (+, −), + 포트로 I − GMIN v [A]를 공급한다 (v = e₊ − e₋).
`SpiceDCCurrentSource(; minimum_conductance=true)`로 만든다. 같은 회로의 `EnvironmentParameters`가 GMIN을 정한다.
"""
struct SpiceDCCurrentSourceGMIN <: Component
    current_A::Float64
    minimum_conductance_S::Float64
    # 사용자가 준 키워드 (회로 환경을 받을 때 다시 만드는 데 쓴다).
    keywords::NamedTuple
end

port_domains(::SpiceDCCurrentSourceGMIN) = (Electrical, Electrical)
@inline function evaluate!(residual, jacobian, component::SpiceDCCurrentSourceGMIN, view, point, mode)
    return evaluate_dissipator!(residual, jacobian, view, point, component.minimum_conductance_S, -component.current_A)
end
