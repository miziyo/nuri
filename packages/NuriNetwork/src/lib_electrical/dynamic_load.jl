# 작업 312r: Dynamic Load (ee_lib/Passive/Dynamic Load), 직류와 단상 교류.
#
# 식 출처: MathWorks 문서 (dynamicload, 매개변수 기본값)와 PC Simscape 측정 (docs/problems/312r-pc-probe.md 4절, 블록 원본은
# 열지 않음). 3상 블록은 power_loads_three_phase.jl의 `DynamicLoadThreePhase`다.

"""
    DynamicLoad(; load_type=:dc, minimum_voltage_V=nothing, minimum_power_W=1e-3, reverse_conductance_S=1e-6,
        transition_width_V=1e-3, rated_frequency_Hz=60, voltage_time_constant_s=0.01, initial_voltage_V=300,
        initial_angle_deg=0, initial_window=:zero, window_samples=64)

Dynamic Load다. 포트 (+, −). `load_type=:dc`이면 `DynamicLoadDC`, `:ac`이면 `DynamicLoadAC`를 돌려준다.
`minimum_voltage_V`의 기본값은 직류 20 V, 교류 200 V (실효값)다.
"""
function DynamicLoad(; load_type=:dc, minimum_voltage_V=nothing, minimum_power_W=1e-3, reverse_conductance_S=1e-6,
        transition_width_V=1e-3, rated_frequency_Hz=60, voltage_time_constant_s=0.01, initial_voltage_V=300,
        initial_angle_deg=0, initial_window=:zero, window_samples=64)
    if load_type == :dc
        minimum_V = minimum_voltage_V === nothing ? 20.0 : minimum_voltage_V
        return DynamicLoadDC(positive_electrical_parameter(minimum_V, :minimum_voltage_V),
            positive_electrical_parameter(minimum_power_W, :minimum_power_W),
            ee_nonnegative_parameter(reverse_conductance_S, :reverse_conductance_S),
            positive_electrical_parameter(transition_width_V, :transition_width_V))
    elseif load_type == :ac
        minimum_V = minimum_voltage_V === nothing ? 200.0 : minimum_voltage_V
        if initial_window != :zero && initial_window != :initial_phasor
            throw(ArgumentError("initial_window must be :zero or :initial_phasor"))
        end
        samples = Int(window_samples)
        if samples < 8
            throw(ArgumentError("window_samples must be at least 8"))
        end
        angle_rad = deg2rad(finite_electrical_parameter(initial_angle_deg, :initial_angle_deg))
        initial_V = ee_nonnegative_parameter(initial_voltage_V, :initial_voltage_V)
        frequency_Hz = positive_electrical_parameter(rated_frequency_Hz, :rated_frequency_Hz)
        return DynamicLoadAC(2pi * frequency_Hz, 1 / frequency_Hz,
            positive_electrical_parameter(minimum_V, :minimum_voltage_V),
            positive_electrical_parameter(voltage_time_constant_s, :voltage_time_constant_s),
            initial_V * cos(angle_rad), initial_V * sin(angle_rad), initial_window == :initial_phasor, samples,
            [EEDynamicLoadSample(0.0, 0.0, 0.0, 0.0, 0.0, 0, true)])
    end
    throw(ArgumentError("load_type must be :dc or :ac"))
end

"""
    DynamicLoadDC

직류 Dynamic Load. 입력 신호 P [W]. p = max(P, P_min), σ(x) = x²(3 − 2x) (x는 0~1로 자름), ΔV = 천이 전압 폭.

    G_low = G_rev + (p/V_min² − G_rev) σ(v/ΔV)
    G = G_low + (p/v² − G_low) σ((v − (V_min − ΔV))/ΔV),   i = G v

v ≥ V_min이면 정전력, 0 < v < V_min이면 저항 V_min²/p, v < 0이면 역방향 컨덕턴스다 (PC 측정). 없는 선택지: 개방 고장.
"""
struct DynamicLoadDC <: Component
    minimum_voltage_V::Float64
    minimum_power_W::Float64
    reverse_conductance_S::Float64
    transition_width_V::Float64
end

port_domains(::DynamicLoadDC) = (Electrical, Electrical)
component_inputs(::DynamicLoadDC) = 1
is_linear(::DynamicLoadDC) = false

@inline function ee_dynamic_load_step(x)
    clipped = x <= 0 ? 0.0 * x : (x >= 1 ? 0.0 * x + 1.0 : x)
    return clipped * clipped * (3 - 2 * clipped)
end

function ee_dynamic_load_current(component::DynamicLoadDC, power_W, voltage)
    p = max(power_W, component.minimum_power_W)
    width = component.transition_width_V
    minimum_V = component.minimum_voltage_V
    low = component.reverse_conductance_S + (p / minimum_V^2 - component.reverse_conductance_S) *
        ee_dynamic_load_step(voltage / width)
    upper = ee_dynamic_load_step((voltage - (minimum_V - width)) / width)
    conductance = dual_value(upper) > 0 ? low + (p / voltage^2 - low) * upper : low
    return conductance * voltage
end

@inline function evaluate!(residual, jacobian, component::DynamicLoadDC, view, point, mode)
    voltage = across_difference(point, view)
    current = ee_dynamic_load_current(component, input(point, view, 1), seed_duals((voltage,))[1])
    slope = current.partials[1]
    evaluate_dissipator!(residual, jacobian, view, point, slope, dual_value(current) - slope * voltage)
    return nothing
end

# 단상 교류 부하가 고른 시각마다 남기는 표본. Y = ∫₀ᵗ v e^(−jωτ) dτ, z = v e^(−jωt) (= dY/dt).
struct EEDynamicLoadSample
    t::Float64
    y_re::Float64
    y_im::Float64
    z_re::Float64
    z_im::Float64
    parent::Int
    start::Bool
end

"""
    DynamicLoadAC

단상 교류 Dynamic Load. 입력 신호 (P [W], Q [var]). 전압 페이저 U는 실효값이고 v = √2 |U| sin(ωt + ∠U)로 정한다.

    X(t) = (√2 j / T) ∫_(t−T)^t v e^(−jωτ) dτ,   T = 1/f₀ (t < T이면 X = 0, Simscape)
    τ dU/dt = X − U,   I = (P − jQ) U / max(|U|, V_min)²,   i = √2 Im(I e^(jωt))

상태는 Y = ∫₀ᵗ v e^(−jωτ) dτ (실수·허수)와 U (실수·허수)다. 창 적분의 지난 값 Y(t − T)는 한 주기에 `window_samples`번
남긴 표본 (Y와 dY/dt)의 3차 Hermite 보간이다. 모드는 표본 기록의 번호다 (1 = 시작, 시각 0에 첫 표본을 남긴다).
`initial_window=:initial_phasor`이면 t < T의 창을 시작 페이저의 사인파로 채운다 (Simscape는 0이라 첫 주기 전류가 틀림).
"""
struct DynamicLoadAC <: Component
    angular_frequency_rad_s::Float64
    period_s::Float64
    minimum_voltage_V::Float64
    voltage_time_constant_s::Float64
    initial_re_V::Float64
    initial_im_V::Float64
    initial_phasor_window::Bool
    window_samples::Int
    memory::Vector{EEDynamicLoadSample}
end

port_domains(::DynamicLoadAC) = (Electrical, Electrical)
component_inputs(::DynamicLoadAC) = 2
component_states(::DynamicLoadAC) = 4
is_linear(::DynamicLoadAC) = false
initial_states(component::DynamicLoadAC) = [0.0, 0.0, component.initial_re_V, component.initial_im_V]
component_guards(::DynamicLoadAC) = 1
guard_directions(::DynamicLoadAC) = (1,)
initial_mode(::DynamicLoadAC) = 1
settled_mode(::DynamicLoadAC, view, point, mode) = mode

ee_dynamic_load_spacing_s(component::DynamicLoadAC) = component.period_s / component.window_samples

@inline function guards!(values, component::DynamicLoadAC, view, point, mode)
    record = component.memory[mode]
    values[view.guards[1]] = record.start ? 1.0 : point.t - (record.t + ee_dynamic_load_spacing_s(component))
    return nothing
end

function next_mode(component::DynamicLoadAC, mode, guard, view, point)
    t = point.t
    voltage = across_difference(point, view)
    angle = component.angular_frequency_rad_s * t
    parent = component.memory[mode].start ? 0 : mode
    # 표본 시각은 격자 위에 둔다 (사건 위치의 반올림 차이가 쌓이지 않게).
    sample_s = parent == 0 ? 0.0 : component.memory[mode].t + ee_dynamic_load_spacing_s(component)
    push!(component.memory, EEDynamicLoadSample(sample_s, state(point, view, 1), state(point, view, 2),
        voltage * cos(angle), -voltage * sin(angle), parent, false))
    return length(component.memory)
end

next_mode(component::DynamicLoadAC, mode, guard) =
    throw(ArgumentError("DynamicLoadAC needs the network point for its samples"))

# 시작 페이저 사인파로 채운 t < 0의 Y(s) = F(s) − F(0), F(τ) = (√2/2j)(U₀τ + conj(U₀) e^(−2jωτ)/(2jω)).
function ee_dynamic_load_virtual_y(component::DynamicLoadAC, s)
    initial = complex(component.initial_re_V, component.initial_im_V)
    omega = component.angular_frequency_rad_s
    antiderivative(tau) = sqrt(2) / 2im * (initial * tau + conj(initial) * exp(-2im * omega * tau) / (2im * omega))
    value = antiderivative(s) - antiderivative(0.0)
    return real(value), imag(value)
end

# 표본 기록에서 Y(s)를 보간한다 (s ≥ 0).
function ee_dynamic_load_history_y(component::DynamicLoadAC, mode, s)
    memory = component.memory
    later = 0
    index = mode
    while index != 0 && memory[index].t > s
        later = index
        index = memory[index].parent
    end
    if index == 0
        # 첫 표본 (t = 0)보다 앞: Y(0) = 0.
        return 0.0, 0.0
    end
    a = memory[index]
    if later == 0
        return a.y_re + a.z_re * (s - a.t), a.y_im + a.z_im * (s - a.t)
    end
    b = memory[later]
    h = b.t - a.t
    u = (s - a.t) / h
    h00 = 2u^3 - 3u^2 + 1
    h10 = u^3 - 2u^2 + u
    h01 = -2u^3 + 3u^2
    h11 = u^3 - u^2
    return h00 * a.y_re + h10 * h * a.z_re + h01 * b.y_re + h11 * h * b.z_re,
        h00 * a.y_im + h10 * h * a.z_im + h01 * b.y_im + h11 * h * b.z_im
end

function ee_dynamic_load_window(component::DynamicLoadAC, view, point, mode)
    s = point.t - component.period_s
    if s < 0 && !component.initial_phasor_window
        return 0.0, 0.0
    end
    if component.memory[mode].start
        past_re, past_im = s < 0 ? ee_dynamic_load_virtual_y(component, s) : (0.0, 0.0)
    elseif s < 0
        past_re, past_im = ee_dynamic_load_virtual_y(component, s)
    else
        past_re, past_im = ee_dynamic_load_history_y(component, mode, s)
    end
    difference_re = state(point, view, 1) - past_re
    difference_im = state(point, view, 2) - past_im
    scale = sqrt(2) / component.period_s
    # X = (√2 j/T)(ΔY).
    return -scale * difference_im, scale * difference_re
end

@inline function ee_dynamic_load_phasor_current(component::DynamicLoadAC, view, point)
    u_re = state(point, view, 3)
    u_im = state(point, view, 4)
    active_W = input(point, view, 1)
    reactive_var = input(point, view, 2)
    denominator = max(u_re^2 + u_im^2, component.minimum_voltage_V^2)
    # (P − jQ)(u_re + j u_im) / denominator.
    return (active_W * u_re + reactive_var * u_im) / denominator, (active_W * u_im - reactive_var * u_re) / denominator
end

@inline function evaluate!(residual, jacobian, component::DynamicLoadAC, view, point, mode)
    current_re, current_im = ee_dynamic_load_phasor_current(component, view, point)
    angle = component.angular_frequency_rad_s * point.t
    # i = √2 Im(I e^(jωt)).
    evaluate_through_source!(residual, view, sqrt(2) * (current_re * sin(angle) + current_im * cos(angle)))
    return nothing
end

@inline function time_derivative!(rate, component::DynamicLoadAC, view, point, mode)
    current_re, current_im = ee_dynamic_load_phasor_current(component, view, point)
    omega = component.angular_frequency_rad_s
    angle = omega * point.t
    evaluate_through_source!(rate, view, sqrt(2) * omega * (current_re * cos(angle) - current_im * sin(angle)))
    return nothing
end

@inline function state_derivatives!(dx, component::DynamicLoadAC, view, point, mode)
    voltage = across_difference(point, view)
    angle = component.angular_frequency_rad_s * point.t
    dx[view.states[1]] = voltage * cos(angle)
    dx[view.states[2]] = -voltage * sin(angle)
    window_re, window_im = ee_dynamic_load_window(component, view, point, mode)
    dx[view.states[3]] = (window_re - state(point, view, 3)) / component.voltage_time_constant_s
    dx[view.states[4]] = (window_im - state(point, view, 4)) / component.voltage_time_constant_s
    return nothing
end
