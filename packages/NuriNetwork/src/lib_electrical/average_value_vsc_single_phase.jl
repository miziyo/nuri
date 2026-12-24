# 작업 312z: Average-Value Voltage Source Converter (단상).
#
# 식 출처: PC Simscape (R2026a) 측정 docs/problems/312z-pc-probe.md 1절 (블록 원본은 열지 않음).
# 직류 전류의 한 주기 이동 평균은 Dynamic Load 단상 (dynamic_load.jl)처럼 고른 시각의 표본을 모드 기록에 남기고
# 3차 Hermite 보간으로 지난 적분값을 구한다.

# 단상 변환기가 고른 시각마다 남기는 표본. Y = ∫₀ᵗ (v_a − v_b) i_a dτ, z = (v_a − v_b) i_a (= dY/dt).
struct EEAverageVSCSample
    t::Float64
    y::Float64
    z::Float64
    parent::Int
    start::Bool
end

"""
    AverageValueVoltageSourceConverter(; input=:modulation, rated_frequency_Hz=60, initial_dc_current_A=0,
        averaging_start_s=1/60, window_samples=128)

Simscape Average-Value Voltage Source Converter (단상)다. 포트 (a, b, +, −). V_dc = v₊ − v₋.
교류 전류 i_a는 a로 들어가 b로 나온다 (변환기로 들어가는 쪽이 양수).

    `input=:modulation` (입력 m):            v_a − v_b = m V_dc
    `input=:magnitude_angle` (입력 V_t, φ):  v_a − v_b = √2 V_t sin(ω t + φ),   ω = 2π f₀
    i_dc = I_dc0                                         (t < Time0)
    i_dc = −(1/V_dc) (1/T) ∫_(t−T)^t (v_a − v_b) i_a dτ    (t ≥ Time0, T = 1/f₀, i_dc는 +로 들어감)

V_t는 실효값 [V], φ는 [rad]이다. 손실은 없다. V_dc는 평균하지 않은 현재 값이다. t − T < 0의 적분은 0으로 본다.
상태는 Y = ∫₀ᵗ (v_a − v_b) i_a dτ 하나다. 지난 값 Y(t − T)는 한 주기에 `window_samples`번 남긴 표본 (Y와 dY/dt)의
3차 Hermite 보간이다. 모드는 표본 기록의 번호다 (1 = 시작, 시각 0에 첫 표본을 남긴다).
V_dc ≤ 0이면 평균 구간의 i_dc를 0으로 둔다 (0으로 나누기를 피한다).

Simscape와 다른 점: Simscape 변조파 방식은 a로 나간 전류가 b로 돌아오지 않는다 (전하 보존을 어긴다, PC 측정).
여기서는 두 방식 모두 b로 돌아온다. b를 접지한 회로에서는 결과가 같다.
"""
struct AverageValueVoltageSourceConverter <: Component
    magnitude_angle::Bool
    angular_frequency_rad_s::Float64
    period_s::Float64
    initial_dc_current_A::Float64
    averaging_start_s::Float64
    window_samples::Int
    memory::Vector{EEAverageVSCSample}
end

function AverageValueVoltageSourceConverter(; input=:modulation, rated_frequency_Hz=60, initial_dc_current_A=0,
        averaging_start_s=1 / 60, window_samples=128)
    if input != :modulation && input != :magnitude_angle
        throw(ArgumentError("input must be :modulation or :magnitude_angle"))
    end
    samples = Int(window_samples)
    if samples < 8
        throw(ArgumentError("window_samples must be at least 8"))
    end
    frequency_Hz = ee_positive_parameter(rated_frequency_Hz, :rated_frequency_Hz)
    return AverageValueVoltageSourceConverter(input == :magnitude_angle, 2pi * frequency_Hz, 1 / frequency_Hz,
        finite_electrical_parameter(initial_dc_current_A, :initial_dc_current_A),
        ee_nonnegative_parameter(averaging_start_s, :averaging_start_s), samples,
        [EEAverageVSCSample(0.0, 0.0, 0.0, 0, true)])
end

port_domains(::AverageValueVoltageSourceConverter) = ntuple(_ -> Electrical, 4)
component_inputs(component::AverageValueVoltageSourceConverter) = component.magnitude_angle ? 2 : 1
# 내부 미지수: a로 들어가는 교류 전류 i_a.
component_internals(::AverageValueVoltageSourceConverter) = 1
component_states(::AverageValueVoltageSourceConverter) = 1
is_linear(::AverageValueVoltageSourceConverter) = false
initial_states(::AverageValueVoltageSourceConverter) = [0.0]
component_guards(::AverageValueVoltageSourceConverter) = 1
guard_directions(::AverageValueVoltageSourceConverter) = (1,)
initial_mode(::AverageValueVoltageSourceConverter) = 1
settled_mode(::AverageValueVoltageSourceConverter, view, point, mode) = mode

ee_average_vsc_spacing_s(component::AverageValueVoltageSourceConverter) =
    component.period_s / component.window_samples

ee_average_vsc_dc_V(point, view) = across(point, view, 3) - across(point, view, 4)

# 교류 전압 v_a − v_b의 지령 (변조파 방식은 V_dc에 곱할 m, 크기·각 방식은 전압 자체)과 시간 미분.
@inline function ee_average_vsc_ac_command(component::AverageValueVoltageSourceConverter, view, point)
    if component.magnitude_angle
        angle = component.angular_frequency_rad_s * point.t + input(point, view, 2)
        peak_V = sqrt(2) * input(point, view, 1)
        return peak_V * sin(angle), peak_V * component.angular_frequency_rad_s * cos(angle)
    end
    return input(point, view, 1), 0.0
end

# 교류 쪽 순시 전력 (v_a − v_b) i_a [W] (변환기로 들어가는 쪽이 양수).
@inline ee_average_vsc_ac_power_W(point, view) = (across(point, view, 1) - across(point, view, 2)) * internal(point, view, 1)

@inline function guards!(values, component::AverageValueVoltageSourceConverter, view, point, mode)
    record = component.memory[mode]
    values[view.guards[1]] = record.start ? 1.0 : point.t - (record.t + ee_average_vsc_spacing_s(component))
    return nothing
end

function next_mode(component::AverageValueVoltageSourceConverter, mode, guard, view, point)
    parent = component.memory[mode].start ? 0 : mode
    # 표본 시각은 격자 위에 둔다 (사건 위치의 반올림 차이가 쌓이지 않게).
    sample_s = parent == 0 ? 0.0 : component.memory[mode].t + ee_average_vsc_spacing_s(component)
    push!(component.memory, EEAverageVSCSample(sample_s, state(point, view, 1), ee_average_vsc_ac_power_W(point, view),
        parent, false))
    return length(component.memory)
end

next_mode(component::AverageValueVoltageSourceConverter, mode, guard) =
    throw(ArgumentError("AverageValueVoltageSourceConverter needs the network point for its samples"))

# 표본 기록에서 Y(s)를 보간한다. 첫 표본 (t = 0)보다 앞은 0이다.
function ee_average_vsc_history(component::AverageValueVoltageSourceConverter, mode, s)
    memory = component.memory
    if s <= 0 || memory[mode].start
        return 0.0
    end
    later = 0
    index = mode
    while index != 0 && memory[index].t > s
        later = index
        index = memory[index].parent
    end
    if index == 0
        return 0.0
    end
    a = memory[index]
    if later == 0
        return a.y + a.z * (s - a.t)
    end
    b = memory[later]
    h = b.t - a.t
    u = (s - a.t) / h
    h00 = 2u^3 - 3u^2 + 1
    h10 = u^3 - 2u^2 + u
    h01 = -2u^3 + 3u^2
    h11 = u^3 - u^2
    return h00 * a.y + h10 * h * a.z + h01 * b.y + h11 * h * b.z
end

"""
    average_vsc_window_power_W(component, view, point, mode)

한 주기 평균 교류 전력 P̄ = (1/T)(Y(t) − Y(t − T)) [W]다. Y(t − T)는 표본 기록의 Hermite 보간이다.
"""
function average_vsc_window_power_W(component::AverageValueVoltageSourceConverter, view, point, mode)
    past = ee_average_vsc_history(component, mode, point.t - component.period_s)
    return (state(point, view, 1) - past) / component.period_s
end

@inline function evaluate!(residual, jacobian, component::AverageValueVoltageSourceConverter, view, point, mode)
    # 교류 전류 i_a가 a로 들어가 b로 나온다.
    add_flow!(residual, view, 1, internal(point, view, 1))
    add_flow!(residual, view, 2, -internal(point, view, 1))
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    # 전압 식 v_a − v_b − (m V_dc 또는 √2 V_t sin(ωt + φ)) = 0.
    command, _ = ee_average_vsc_ac_command(component, view, point)
    row = view.internals[1]
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    if component.magnitude_angle
        add_equation!(residual, view, 1, across(point, view, 1) - across(point, view, 2) - command)
    else
        add_equation!(residual, view, 1, across(point, view, 1) - across(point, view, 2) -
            command * ee_average_vsc_dc_V(point, view))
        add_jacobian!(jacobian, row, port_node(view, 3), -command)
        add_jacobian!(jacobian, row, port_node(view, 4), command)
    end
    # 직류 전류 (+로 들어감).
    if point.t < component.averaging_start_s
        add_flow!(residual, view, 3, component.initial_dc_current_A)
        add_flow!(residual, view, 4, -component.initial_dc_current_A)
        return nothing
    end
    dc_V = ee_average_vsc_dc_V(point, view)
    if dc_V <= 0
        return nothing
    end
    # i_dc = −P̄/V_dc, ∂i_dc/∂V_dc = P̄/V_dc² = −i_dc/V_dc.
    dc_A = -average_vsc_window_power_W(component, view, point, mode) / dc_V
    add_flow!(residual, view, 3, dc_A)
    add_flow!(residual, view, 4, -dc_A)
    stamp_conductance!(jacobian, view, 3, 4, -dc_A / dc_V)
    return nothing
end

@inline function time_derivative!(rate, component::AverageValueVoltageSourceConverter, view, point, mode)
    if component.magnitude_angle
        _, slope = ee_average_vsc_ac_command(component, view, point)
        add_equation!(rate, view, 1, -slope)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::AverageValueVoltageSourceConverter, view, point, mode)
    dx[view.states[1]] = ee_average_vsc_ac_power_W(point, view)
    return nothing
end
