# 작업 310u: Programmable Voltage Source, Programmable Voltage Source (Three-Phase).
#
# 식 출처는 MathWorks 문서 (programmablevoltagesource, programmablevoltagesourcethreephase)다. 문서는 변화 방식
# (Constant, Ramp, Step, Modulation)과 그 매개변수만 쓰고 함수 꼴은 쓰지 않는다. 함수 꼴은 Specialized Power Systems의
# Programmable Voltage Source와 같게 둔다 (변화는 시작 시각부터 정지 시각 전까지만, 정지 뒤에는 처음 값). 가정은
# docs/reports/310u-programmable-voltage-source.md에 적는다. 312g: PC Simscape 기록 (docs/problems/173 1, 2번)으로
# 경사는 정지 뒤 마지막 값을 지키고, 고조파 각에는 위상 변화 Φ를 넣지 않는다 (예전 방식은 키워드로 남김).

"""
    ProgrammableVariation(; mode=:constant, base=0, rate=1, step=1, modulation_magnitude=1,
                          modulation_frequency_Hz=1, start_s=1, stop_s=2, ramp_hold=true)

시간에 따라 바뀌는 값 x(t) 하나 (크기, 주파수, 위상, 직류)다. t₁ ≤ t < t₂ (시작·정지 시각)에서만 바뀐다:

    :constant     x = x₀
    :ramp         x = x₀ + r (t − t₁)
    :step         x = x₀ + Δ
    :modulation   x = x₀ + m sin(2π f_m (t − t₁))

창 밖에서는 x = x₀다. 다만 `ramp_hold = true` (기본, Simscape)면 경사는 정지 시각 뒤에 마지막 값 x₀ + r (t₂ − t₁)을 지킨다.
"""
struct ProgrammableVariation
    mode::Symbol
    base::Float64
    rate::Float64
    step::Float64
    modulation_magnitude::Float64
    modulation_rad_s::Float64
    start_s::Float64
    stop_s::Float64
    ramp_hold::Bool
end

function ProgrammableVariation(; mode=:constant, base=0, rate=1, step=1, modulation_magnitude=1,
                               modulation_frequency_Hz=1, start_s=1, stop_s=2, ramp_hold=true)
    if mode !== :constant && mode !== :ramp && mode !== :step && mode !== :modulation
        throw(ArgumentError("variation mode must be :constant, :ramp, :step or :modulation"))
    end
    start_s = finite_electrical_parameter(start_s, :start_s)
    stop_s = finite_electrical_parameter(stop_s, :stop_s)
    if stop_s < start_s
        throw(ArgumentError("variation stop time must not be before start time"))
    end
    return ProgrammableVariation(mode, finite_electrical_parameter(base, :base), finite_electrical_parameter(rate, :rate),
        finite_electrical_parameter(step, :step), finite_electrical_parameter(modulation_magnitude,
        :modulation_magnitude), 2pi * positive_electrical_parameter(modulation_frequency_Hz, :modulation_frequency_Hz),
        start_s, stop_s, Bool(ramp_hold))
end

@inline programmable_active(variation::ProgrammableVariation, time_s) =
    variation.mode !== :constant && time_s >= variation.start_s && time_s < variation.stop_s

"""
    programmable_value_rate(variation::ProgrammableVariation, time_s)

x(t)와 dx/dt를 돌려준다 (식은 `ProgrammableVariation`).
"""
function programmable_value_rate(variation::ProgrammableVariation, time_s)
    if variation.mode === :ramp && variation.ramp_hold && time_s >= variation.stop_s
        return variation.base + variation.rate * (variation.stop_s - variation.start_s), 0.0
    end
    if !programmable_active(variation, time_s)
        return variation.base, 0.0
    end
    elapsed_s = time_s - variation.start_s
    if variation.mode === :ramp
        return variation.base + variation.rate * elapsed_s, variation.rate
    elseif variation.mode === :step
        return variation.base + variation.step, 0.0
    end
    angle_rad = variation.modulation_rad_s * elapsed_s
    return variation.base + variation.modulation_magnitude * sin(angle_rad),
        variation.modulation_magnitude * variation.modulation_rad_s * cos(angle_rad)
end

"""
    programmable_integral(variation::ProgrammableVariation, time_s)

∫₀ᵗ x(τ) dτ다. x₀ t에 창 [t₁, min(t, t₂)] 안의 변화분 (경사 r τ²/2, 계단 Δ τ, 변조 m (1 − cos ω_m τ)/ω_m,
τ = min(t, t₂) − t₁, 경사를 지키면 정지 뒤 r (t₂ − t₁)(t − t₂)도)을 더한다. 주파수 변화를 위상각 θ = 2π ∫ f dt로 적분할 때 쓴다.
"""
function programmable_integral(variation::ProgrammableVariation, time_s)
    integral = variation.base * time_s
    if variation.mode === :constant || time_s <= variation.start_s
        return integral
    end
    duration_s = min(time_s, variation.stop_s) - variation.start_s
    if variation.mode === :ramp
        held = variation.ramp_hold ? variation.rate * duration_s * max(time_s - variation.stop_s, 0.0) : 0.0
        return integral + variation.rate * duration_s^2 / 2 + held
    elseif variation.mode === :step
        return integral + variation.step * duration_s
    end
    return integral + variation.modulation_magnitude * (1 - cos(variation.modulation_rad_s * duration_s)) /
        variation.modulation_rad_s
end

"""
    ProgrammableWaveform

Programmable Voltage Source의 파형이다. 크기 M(t), 주파수 F(t) [Hz], 위상 Φ(t) [rad], 직류 D(t)에서

    θ(t) = 2π ∫₀ᵗ F dτ + Φ(t)
    w(t) = D(t) + s M(t) [sin(θ + θ_k) + Σ_h r_h sin(h θ_F + φ_h + σ_h θ_k)],   θ_F = 2π ∫₀ᵗ F dτ

이다. 고조파 각에는 위상 Φ를 넣지 않는다 (Simscape, docs/problems/173 2번). `harmonics_follow_phase = true`면 예전처럼
h θ를 쓴다. 고조파 합은 고조파 창 [t_h1, t_h2) 안에서만 더한다. s는 크기 배율 (3상은 √2/√3), θ_k는 상 위치,
σ_h는 고조파 상순 (양 +1, 음 −1, 영 0)이다.
"""
struct ProgrammableWaveform <: Waveform
    magnitude::ProgrammableVariation
    frequency::ProgrammableVariation
    phase::ProgrammableVariation
    dc::ProgrammableVariation
    magnitude_scale::Float64
    phase_offset_rad::Float64
    harmonic_orders::Vector{Float64}
    harmonic_ratios::Vector{Float64}
    harmonic_phases_rad::Vector{Float64}
    harmonic_sequences::Vector{Float64}
    harmonic_start_s::Float64
    harmonic_stop_s::Float64
    harmonics_follow_phase::Bool
end

# w(t)와 dw/dt.
function programmable_waveform_value_rate(waveform::ProgrammableWaveform, time_s)
    magnitude, magnitude_rate = programmable_value_rate(waveform.magnitude, time_s)
    frequency_Hz, _ = programmable_value_rate(waveform.frequency, time_s)
    phase_rad, phase_rate = programmable_value_rate(waveform.phase, time_s)
    dc, dc_rate = programmable_value_rate(waveform.dc, time_s)
    frequency_angle_rad = 2pi * programmable_integral(waveform.frequency, time_s)
    angle_rad = frequency_angle_rad + phase_rad
    angle_rate = 2pi * frequency_Hz + phase_rate
    harmonic_base_rad = waveform.harmonics_follow_phase ? angle_rad : frequency_angle_rad
    harmonic_rate = waveform.harmonics_follow_phase ? angle_rate : 2pi * frequency_Hz
    shape = sin(angle_rad + waveform.phase_offset_rad)
    shape_slope = cos(angle_rad + waveform.phase_offset_rad)
    harmonic_slope = 0.0
    if time_s >= waveform.harmonic_start_s && time_s < waveform.harmonic_stop_s
        for n in eachindex(waveform.harmonic_orders)
            order = waveform.harmonic_orders[n]
            harmonic_angle = order * harmonic_base_rad + waveform.harmonic_phases_rad[n] +
                waveform.harmonic_sequences[n] * waveform.phase_offset_rad
            shape += waveform.harmonic_ratios[n] * sin(harmonic_angle)
            harmonic_slope += waveform.harmonic_ratios[n] * order * cos(harmonic_angle)
        end
    end
    scale = waveform.magnitude_scale
    value = dc + scale * magnitude * shape
    rate = dc_rate + scale * (magnitude_rate * shape + magnitude * (shape_slope * angle_rate +
        harmonic_slope * harmonic_rate))
    return value, rate
end

waveform_value(waveform::ProgrammableWaveform, time_s) = programmable_waveform_value_rate(waveform, time_s)[1]
waveform_rate(waveform::ProgrammableWaveform, time_s) = programmable_waveform_value_rate(waveform, time_s)[2]

# 사용자 키워드 묶음 (방식, 값, 경사, 계단, 변조 크기·주파수, 시작, 정지)에서 변화를 만든다.
function programmable_variation(mode, base, rate, step, modulation_magnitude, modulation_frequency_Hz, start_s, stop_s;
                                ramp_hold=true)
    return ProgrammableVariation(; mode, base, rate, step, modulation_magnitude, modulation_frequency_Hz, start_s,
        stop_s, ramp_hold)
end

# 고조파 키워드를 검사한다. 상순 1 → +1, 2 → −1, 0 → 0.
function programmable_harmonics(harmonics, orders, ratios, phases_deg, sequences)
    if !Bool(harmonics)
        return Float64[], Float64[], Float64[], Float64[]
    end
    count = length(orders)
    if length(ratios) != count || length(phases_deg) != count || length(sequences) != count
        throw(ArgumentError("harmonic orders, ratios, phase shifts and sequences need the same length"))
    end
    signs = Float64[]
    for sequence in sequences
        if sequence == 1
            push!(signs, 1.0)
        elseif sequence == 2
            push!(signs, -1.0)
        elseif sequence == 0
            push!(signs, 0.0)
        else
            throw(ArgumentError("harmonic sequences must be 0, 1 or 2"))
        end
    end
    orders = [positive_electrical_parameter(order, :harmonic_orders) for order in orders]
    ratios = [finite_electrical_parameter(ratio, :harmonic_ratios) for ratio in ratios]
    phases_rad = [deg2rad(finite_electrical_parameter(phase, :harmonic_phases_deg)) for phase in phases_deg]
    return orders, ratios, phases_rad, signs
end

"""
    ProgrammableVoltageSource(; magnitude_mode=:constant, magnitude_V=100, magnitude_rate_V_s=1, magnitude_step_V=1,
                              magnitude_modulation_V=1, magnitude_modulation_Hz=1, magnitude_start_s=1,
                              magnitude_stop_s=2, frequency_mode=:constant, frequency_Hz=60, frequency_rate_Hz_s=1,
                              frequency_step_Hz=1, frequency_modulation_Hz=1, frequency_modulation_frequency_Hz=1,
                              frequency_start_s=1, frequency_stop_s=2, phase_mode=:constant, phase_deg=0,
                              phase_rate_deg_s=1, phase_step_deg=1, phase_modulation_deg=1, phase_modulation_Hz=1,
                              phase_start_s=1, phase_stop_s=2, dc_mode=:constant, dc_V=0, dc_rate_V_s=1, dc_step_V=1,
                              dc_modulation_V=1, dc_modulation_Hz=1, dc_start_s=1, dc_stop_s=2, harmonics=false,
                              harmonic_orders=[5, 7, 11, 13], harmonic_ratios=[0.1, 0.1, 0.1, 0.1],
                              harmonic_phases_deg=[0, 0, 0, 0], harmonic_start_s=-Inf, harmonic_stop_s=Inf,
                              ramp_hold=true, harmonics_follow_phase=false)

Programmable Voltage Source다. 포트 (+, −). v₊ − v₋ = D(t) + M(t) [sin θ + Σ_h r_h sin(h θ + φ_h)],
θ = 2π ∫ F dt + Φ(t)다 (`ProgrammableWaveform`, 크기 M은 첨두값). 각 값의 변화는 `ProgrammableVariation`을 본다.
경사는 정지 뒤 마지막 값을 지키고 (`ramp_hold`), 고조파 각에는 Φ를 넣지 않는다 (`harmonics_follow_phase`).
둘 다 Simscape 기록에 맞춘 기본값이다 (docs/problems/173 1, 2번). 외부 입력 (External) 방식과 잡음은 없다.
"""
function ProgrammableVoltageSource(; magnitude_mode=:constant, magnitude_V=100, magnitude_rate_V_s=1,
                                   magnitude_step_V=1, magnitude_modulation_V=1, magnitude_modulation_Hz=1,
                                   magnitude_start_s=1, magnitude_stop_s=2, frequency_mode=:constant, frequency_Hz=60,
                                   frequency_rate_Hz_s=1, frequency_step_Hz=1, frequency_modulation_Hz=1,
                                   frequency_modulation_frequency_Hz=1, frequency_start_s=1, frequency_stop_s=2,
                                   phase_mode=:constant, phase_deg=0, phase_rate_deg_s=1, phase_step_deg=1,
                                   phase_modulation_deg=1, phase_modulation_Hz=1, phase_start_s=1, phase_stop_s=2,
                                   dc_mode=:constant, dc_V=0, dc_rate_V_s=1, dc_step_V=1, dc_modulation_V=1,
                                   dc_modulation_Hz=1, dc_start_s=1, dc_stop_s=2, harmonics=false,
                                   harmonic_orders=[5, 7, 11, 13], harmonic_ratios=[0.1, 0.1, 0.1, 0.1],
                                   harmonic_phases_deg=[0, 0, 0, 0], harmonic_start_s=-Inf, harmonic_stop_s=Inf,
                                   ramp_hold=true, harmonics_follow_phase=false)
    magnitude = programmable_variation(magnitude_mode, magnitude_V, magnitude_rate_V_s, magnitude_step_V,
        magnitude_modulation_V, magnitude_modulation_Hz, magnitude_start_s, magnitude_stop_s; ramp_hold)
    frequency = programmable_variation(frequency_mode, frequency_Hz, frequency_rate_Hz_s, frequency_step_Hz,
        frequency_modulation_Hz, frequency_modulation_frequency_Hz, frequency_start_s, frequency_stop_s; ramp_hold)
    phase = programmable_variation(phase_mode, deg2rad(phase_deg), deg2rad(phase_rate_deg_s), deg2rad(phase_step_deg),
        deg2rad(phase_modulation_deg), phase_modulation_Hz, phase_start_s, phase_stop_s; ramp_hold)
    dc = programmable_variation(dc_mode, dc_V, dc_rate_V_s, dc_step_V, dc_modulation_V, dc_modulation_Hz, dc_start_s,
        dc_stop_s; ramp_hold)
    orders, ratios, phases_rad, _ = programmable_harmonics(harmonics, harmonic_orders, harmonic_ratios,
        harmonic_phases_deg, ones(length(harmonic_orders)))
    waveform = ProgrammableWaveform(magnitude, frequency, phase, dc, 1.0, 0.0, orders, ratios, phases_rad,
        zeros(length(orders)), Float64(harmonic_start_s), Float64(harmonic_stop_s), Bool(harmonics_follow_phase))
    return WaveformVoltageSource(waveform)
end

"""
    ProgrammableVoltageSourceThreePhase(; magnitude_mode=:constant, line_voltage_rms_V=100, magnitude_rate_V_s=1,
                                        magnitude_step_V=1, magnitude_modulation_V=1, magnitude_modulation_Hz=1,
                                        magnitude_start_s=1, magnitude_stop_s=2, frequency_mode=:constant,
                                        frequency_Hz=60, frequency_rate_Hz_s=1, frequency_step_Hz=1,
                                        frequency_modulation_Hz=1, frequency_modulation_frequency_Hz=1,
                                        frequency_start_s=1, frequency_stop_s=2, phase_mode=:constant, phase_deg=0,
                                        phase_rate_deg_s=1, phase_step_deg=1, phase_modulation_deg=1,
                                        phase_modulation_Hz=1, phase_start_s=1, phase_stop_s=2, impedance=:none,
                                        short_circuit_power_VA=1e6, xr_ratio=15, resistance_Ohm=0.01,
                                        inductance_H=3.97e-4, parasitic_conductance_S=1e-6, harmonics=false,
                                        harmonic_orders=[5, 7, 11, 13], harmonic_ratios=[0.1, 0.1, 0.1, 0.1],
                                        harmonic_phases_deg=[0, 0, 0, 0], harmonic_sequences=[1, 1, 1, 1],
                                        harmonic_start_s=-Inf, harmonic_stop_s=Inf, ramp_hold=true,
                                        harmonics_follow_phase=false)

Programmable Voltage Source (Three-Phase)다. 포트 (a, b, c, n). 크기 M(t)는 선간 실효값이고 상 k (n 기준) 원천 전압은

    v_k = (√2/√3) M(t) [sin(θ + θ_k) + Σ_h r_h sin(h θ + φ_h + σ_h θ_k)],   θ = 2π ∫ F dt + Φ(t)

이다 (θ_a = 0, θ_b = −2π/3, θ_c = 2π/3, σ_h: 상순 1 → +1, 2 → −1, 0 → 0). 원천 뒤 직렬 R, L과 병렬 누설 G는
Voltage Source (Three-Phase)와 같다 (`three_phase_source_impedance`, R·L 계산에는 처음 크기·주파수를 쓴다).
"""
function ProgrammableVoltageSourceThreePhase(; magnitude_mode=:constant, line_voltage_rms_V=100, magnitude_rate_V_s=1,
                                             magnitude_step_V=1, magnitude_modulation_V=1, magnitude_modulation_Hz=1,
                                             magnitude_start_s=1, magnitude_stop_s=2, frequency_mode=:constant,
                                             frequency_Hz=60, frequency_rate_Hz_s=1, frequency_step_Hz=1,
                                             frequency_modulation_Hz=1, frequency_modulation_frequency_Hz=1,
                                             frequency_start_s=1, frequency_stop_s=2, phase_mode=:constant,
                                             phase_deg=0, phase_rate_deg_s=1, phase_step_deg=1, phase_modulation_deg=1,
                                             phase_modulation_Hz=1, phase_start_s=1, phase_stop_s=2, impedance=:none,
                                             short_circuit_power_VA=1e6, xr_ratio=15, resistance_Ohm=0.01,
                                             inductance_H=3.97e-4, parasitic_conductance_S=1e-6, harmonics=false,
                                             harmonic_orders=[5, 7, 11, 13], harmonic_ratios=[0.1, 0.1, 0.1, 0.1],
                                             harmonic_phases_deg=[0, 0, 0, 0], harmonic_sequences=[1, 1, 1, 1],
                                             harmonic_start_s=-Inf, harmonic_stop_s=Inf, ramp_hold=true,
                                             harmonics_follow_phase=false)
    magnitude = programmable_variation(magnitude_mode, line_voltage_rms_V, magnitude_rate_V_s, magnitude_step_V,
        magnitude_modulation_V, magnitude_modulation_Hz, magnitude_start_s, magnitude_stop_s; ramp_hold)
    frequency = programmable_variation(frequency_mode, frequency_Hz, frequency_rate_Hz_s, frequency_step_Hz,
        frequency_modulation_Hz, frequency_modulation_frequency_Hz, frequency_start_s, frequency_stop_s; ramp_hold)
    phase = programmable_variation(phase_mode, deg2rad(phase_deg), deg2rad(phase_rate_deg_s), deg2rad(phase_step_deg),
        deg2rad(phase_modulation_deg), phase_modulation_Hz, phase_start_s, phase_stop_s; ramp_hold)
    dc = ProgrammableVariation(; base=0)
    orders, ratios, phases_rad, signs = programmable_harmonics(harmonics, harmonic_orders, harmonic_ratios,
        harmonic_phases_deg, harmonic_sequences)
    waveforms = Waveform[]
    for phase_number in 1:3
        push!(waveforms, ProgrammableWaveform(magnitude, frequency, phase, dc, sqrt(2) / sqrt(3),
            ee_phase_offset_rad(phase_number), orders, ratios, phases_rad, signs, Float64(harmonic_start_s),
            Float64(harmonic_stop_s), Bool(harmonics_follow_phase)))
    end
    voltage_V = ee_nonnegative_parameter(line_voltage_rms_V, :line_voltage_rms_V)
    resistance, inductance = three_phase_source_impedance(impedance, voltage_V,
        positive_electrical_parameter(frequency_Hz, :frequency_Hz), short_circuit_power_VA, xr_ratio, resistance_Ohm,
        inductance_H)
    return ThreePhaseVoltageSource(waveforms, resistance, inductance,
        ee_nonnegative_parameter(parasitic_conductance_S, :parasitic_conductance_S))
end
