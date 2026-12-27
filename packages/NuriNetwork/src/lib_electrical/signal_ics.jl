# 작업 305d: Operational Transconductance Amplifier, Voltage-Controlled Oscillator, Controlled PWM Voltage.
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 문서에 없는 것 (가정)은 부품 docstring에 적는다.

# 포트 pos와 neg 사이 전압원 v_pos − v_neg = V + R i (i는 pos로 들어가는 전류, 내부 미지수 k).
# V의 대수 미지수에 대한 편미분은 호출한 쪽이 더한다.
@inline function ee_stamp_voltage_branch!(residual, jacobian, view, point, pos, neg, k, value_V, resistance_Ohm)
    current_A = internal(point, view, k)
    add_flow!(residual, view, pos, current_A)
    add_flow!(residual, view, neg, -current_A)
    stamp_internal_flow!(jacobian, view, pos, neg, k, 1.0)
    add_equation!(residual, view, k, across(point, view, pos) - across(point, view, neg) - value_V -
        resistance_Ohm * current_A)
    stamp_across_difference!(jacobian, view, k, pos, neg)
    add_jacobian!(jacobian, view.internals[k], view.internals[k], -resistance_Ohm)
    return current_A
end

"""
    OTA(; transconductance_S=9600e-6, input_resistance_Ohm=25e3, output_resistance_Ohm=3e6,
        reference_control_current_A=500e-6, dynamics=:none, bandwidth_Hz=2e6, current_slew_rate_A_s=2e6,
        initial_current_A=0, minimum_output_V=-15, maximum_output_V=15, limit_resistance_Ohm=1,
        minimum_control_current_A=1e-9)

Operational Transconductance Amplifier다. 포트 (+, −, C, OUT). C와 OUT은 기준 (0 V)에 대한 포트다.

    v = v₊ − v₋,   i_c = max(i_C, i_c,min),   g_m = g_m0 i_c/i_c0,   R_in = R_in0 i_c0/i_c,   R_out = R_out0 i_c0/i_c
    i_gm = clamp(g_m v, −i_c, i_c),   i_gm + i_o = v_o/R_out

i_o는 OUT으로 들어가는 전류다. v_o가 [V_min, V_max] 밖이면 OUT과 기준 사이에 저항 R_lim을 더한다
(i_o에 (v_o − V_max)/R_lim 또는 (v_o − V_min)/R_lim). dynamics = :finite_bandwidth이면 상태 x가

    dx/dt = clamp(2π f (g_m v − x), −μ, μ),   i_gm = clamp(x, −i_c, i_c)

이다. 가정: C 포트는 기준과 단락이고 (전압 0), i_C는 C로 들어가는 전류다. 출력 제한 저항은 경계 밖 초과분에만
흐른다. 띠 제한 상태는 제한 없이 움직이고 출력만 ±i_c로 자른다 (305a Band-Limited Op-Amp와 같은 방식).
"""
struct OTA <: Component
    transconductance_S::Float64
    input_resistance_Ohm::Float64
    output_resistance_Ohm::Float64
    reference_control_current_A::Float64
    finite_bandwidth::Bool
    angular_bandwidth_rad_s::Float64
    current_slew_rate_A_s::Float64
    initial_current_A::Float64
    minimum_output_V::Float64
    maximum_output_V::Float64
    limit_resistance_Ohm::Float64
    minimum_control_current_A::Float64

    function OTA(; transconductance_S=9600e-6, input_resistance_Ohm=25e3, output_resistance_Ohm=3e6,
            reference_control_current_A=500e-6, dynamics=:none, bandwidth_Hz=2e6, current_slew_rate_A_s=2e6,
            initial_current_A=0, minimum_output_V=-15, maximum_output_V=15, limit_resistance_Ohm=1,
            minimum_control_current_A=1e-9)
        if dynamics != :none && dynamics != :finite_bandwidth
            throw(ArgumentError("dynamics must be :none or :finite_bandwidth"))
        end
        minimum_V, maximum_V = ee_check_output_range(minimum_output_V, maximum_output_V)
        return new(positive_electrical_parameter(transconductance_S, :transconductance_S),
            positive_electrical_parameter(input_resistance_Ohm, :input_resistance_Ohm),
            positive_electrical_parameter(output_resistance_Ohm, :output_resistance_Ohm),
            positive_electrical_parameter(reference_control_current_A, :reference_control_current_A),
            dynamics == :finite_bandwidth, 2pi * positive_electrical_parameter(bandwidth_Hz, :bandwidth_Hz),
            positive_electrical_parameter(current_slew_rate_A_s, :current_slew_rate_A_s),
            finite_electrical_parameter(initial_current_A, :initial_current_A), minimum_V, maximum_V,
            positive_electrical_parameter(limit_resistance_Ohm, :limit_resistance_Ohm),
            positive_electrical_parameter(minimum_control_current_A, :minimum_control_current_A))
    end
end

port_domains(::OTA) = (Electrical, Electrical, Electrical, Electrical)
component_internals(::OTA) = 1
component_states(component::OTA) = component.finite_bandwidth ? 1 : 0
initial_states(component::OTA) = component.finite_bandwidth ? [component.initial_current_A] : Float64[]
has_state_dependent_coefficients(component::OTA) = component.finite_bandwidth
is_linear(::OTA) = false

# 제어 전류 i_c와 그 i_C에 대한 기울기 (하한에 걸리면 0).
@inline function ota_control_current(component::OTA, current_A)
    if current_A > component.minimum_control_current_A
        return current_A, 1.0
    end
    return component.minimum_control_current_A, 0.0
end

@inline function evaluate!(residual, jacobian, component::OTA, view, point, mode)
    control_column = view.internals[1]
    control_A, control_slope = ota_control_current(component, ee_stamp_ground_short!(residual, jacobian, view,
        point, 3, 1))
    ratio = control_A / component.reference_control_current_A
    ratio_slope = control_slope / component.reference_control_current_A

    # 입력 저항 R_in = R_in0 i_c0/i_c: + → − 전류 v i_c/(R_in0 i_c0).
    input_V = across(point, view, 1) - across(point, view, 2)
    input_S = ratio / component.input_resistance_Ohm
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, input_S)
    input_column_slope = input_V * ratio_slope / component.input_resistance_Ohm
    add_jacobian!(jacobian, port_node(view, 1), control_column, input_column_slope)
    add_jacobian!(jacobian, port_node(view, 2), control_column, -input_column_slope)

    # 출력: OUT으로 들어가는 전류 i_o = v_o/R_out − i_gm (+ 제한 저항 전류).
    output_V = across(point, view, 4)
    output_node = port_node(view, 4)
    output_S = ratio / component.output_resistance_Ohm
    add_flow!(residual, view, 4, output_S * output_V)
    add_jacobian!(jacobian, output_node, output_node, output_S)
    add_jacobian!(jacobian, output_node, control_column, output_V * ratio_slope / component.output_resistance_Ohm)
    if output_V > component.maximum_output_V
        add_flow!(residual, view, 4, (output_V - component.maximum_output_V) / component.limit_resistance_Ohm)
        add_jacobian!(jacobian, output_node, output_node, 1 / component.limit_resistance_Ohm)
    elseif output_V < component.minimum_output_V
        add_flow!(residual, view, 4, (output_V - component.minimum_output_V) / component.limit_resistance_Ohm)
        add_jacobian!(jacobian, output_node, output_node, 1 / component.limit_resistance_Ohm)
    end

    # i_gm과 편미분 (v, i_C).
    if component.finite_bandwidth
        demand_A = state(point, view, 1)
        demand_by_input = 0.0
        demand_by_control = 0.0
    else
        demand_A = component.transconductance_S * ratio * input_V
        demand_by_input = component.transconductance_S * ratio
        demand_by_control = component.transconductance_S * ratio_slope * input_V
    end
    if demand_A > control_A
        gm_current_A = control_A
        gm_by_input = 0.0
        gm_by_control = control_slope
    elseif demand_A < -control_A
        gm_current_A = -control_A
        gm_by_input = 0.0
        gm_by_control = -control_slope
    else
        gm_current_A = demand_A
        gm_by_input = demand_by_input
        gm_by_control = demand_by_control
    end
    add_flow!(residual, view, 4, -gm_current_A)
    add_jacobian!(jacobian, output_node, port_node(view, 1), -gm_by_input)
    add_jacobian!(jacobian, output_node, port_node(view, 2), gm_by_input)
    add_jacobian!(jacobian, output_node, control_column, -gm_by_control)
    return nothing
end

@inline function state_derivatives!(dx, component::OTA, view, point, mode)
    if component.finite_bandwidth
        control_A, _ = ota_control_current(component, internal(point, view, 1))
        input_V = across(point, view, 1) - across(point, view, 2)
        demand_A = component.transconductance_S * control_A / component.reference_control_current_A * input_V
        dx[view.states[1]] = ee_clamp(component.angular_bandwidth_rad_s * (demand_A - state(point, view, 1)),
            -component.current_slew_rate_A_s, component.current_slew_rate_A_s)
    end
    return nothing
end

"""
    VoltageControlledOscillator(; frequency_dependence=:linear, nominal_frequency_Hz=1000, nominal_input_V=0.5,
        frequency_gain_Hz_V=1, minimum_input_V=0, maximum_input_V=1, input_V_table=[0, 0.2, 0.4, 0.6, 0.8, 1],
        frequency_deviation_Hz_table=[-1000, -329, -51, 162, 342, 500], amplitude_V=1, input_resistance_Ohm=Inf,
        output_resistance_Ohm=0, dynamics=:none, time_constant_s=1e-3, initial_frequency_Hz=1000)

Voltage-Controlled Oscillator다. 포트 (1+, 1−, 2+, 2−). 입력 v_in = v₁₊ − v₁₋, 출력 v_out = v₂₊ − v₂₋.

    v_lim = clamp(v_in, v_min, v_max),   dΦ/dt = 2π Δf,   v_out = A sin(2π f_nom t + Φ) − R_out i_out

Δf(v_lim)는 :linear이면 k (v_lim − v_nom), :tabulated이면 표 (전압, 주파수 편차)의 선형 보간이다 (v_min, v_max는 표의
처음·끝). dynamics = :tracking이면 Δf가 상태이고 dΔf/dt = (Δf(v_lim) − Δf)/τ, 처음 Δf = f_init − f_nom이다.
i_out은 2+에서 바깥으로 나가는 전류, 입력은 R_in (Inf이면 전류 0)이다. 처음 Φ = 0.

가정: 문서 식 Φ̇ = 2π F와 출력 사인의 f_nom t 항을 함께 쓰면 주파수가 두 번 더해지므로, Φ는 공칭에서 벗어난
편차 Δf = F − f_nom만 적분한다 (표가 "공칭에서의 주파수 편차"인 것과 맞다). Initial frequency는 추적 동특성의
처음 값으로만 쓴다.
"""
struct VoltageControlledOscillator <: Component
    nominal_frequency_Hz::Float64
    tabulated::Bool
    nominal_input_V::Float64
    frequency_gain_Hz_V::Float64
    minimum_input_V::Float64
    maximum_input_V::Float64
    input_V_table::Vector{Float64}
    frequency_deviation_Hz_table::Vector{Float64}
    amplitude_V::Float64
    input_conductance_S::Float64
    output_resistance_Ohm::Float64
    tracking::Bool
    time_constant_s::Float64
    initial_frequency_Hz::Float64

    function VoltageControlledOscillator(; frequency_dependence=:linear, nominal_frequency_Hz=1000,
            nominal_input_V=0.5, frequency_gain_Hz_V=1, minimum_input_V=0, maximum_input_V=1,
            input_V_table=[0, 0.2, 0.4, 0.6, 0.8, 1], frequency_deviation_Hz_table=[-1000, -329, -51, 162, 342, 500],
            amplitude_V=1, input_resistance_Ohm=Inf, output_resistance_Ohm=0, dynamics=:none, time_constant_s=1e-3,
            initial_frequency_Hz=1000)
        if frequency_dependence != :linear && frequency_dependence != :tabulated
            throw(ArgumentError("frequency_dependence must be :linear or :tabulated"))
        end
        if dynamics != :none && dynamics != :tracking
            throw(ArgumentError("dynamics must be :none or :tracking"))
        end
        voltages = Float64.(collect(input_V_table))
        deviations = Float64.(collect(frequency_deviation_Hz_table))
        tabulated = frequency_dependence == :tabulated
        if tabulated
            if length(voltages) < 2 || length(voltages) != length(deviations)
                throw(ArgumentError("input_V_table and frequency_deviation_Hz_table need the same length ≥ 2"))
            end
            for k in 2:length(voltages)
                if voltages[k] <= voltages[k - 1]
                    throw(ArgumentError("input_V_table must be strictly increasing"))
                end
            end
            minimum_V = voltages[1]
            maximum_V = voltages[end]
        else
            minimum_V = finite_electrical_parameter(minimum_input_V, :minimum_input_V)
            maximum_V = finite_electrical_parameter(maximum_input_V, :maximum_input_V)
            if minimum_V >= maximum_V
                throw(ArgumentError("minimum_input_V must be less than maximum_input_V"))
            end
        end
        # Inf (기본값)는 입력 전류 0이다.
        input_conductance_S = 0.0
        if !isinf(input_resistance_Ohm)
            input_conductance_S = 1 / positive_electrical_parameter(input_resistance_Ohm, :input_resistance_Ohm)
        end
        return new(positive_electrical_parameter(nominal_frequency_Hz, :nominal_frequency_Hz), tabulated,
            finite_electrical_parameter(nominal_input_V, :nominal_input_V),
            finite_electrical_parameter(frequency_gain_Hz_V, :frequency_gain_Hz_V), minimum_V, maximum_V, voltages,
            deviations, positive_electrical_parameter(amplitude_V, :amplitude_V),
            input_conductance_S,
            ee_nonnegative_parameter(output_resistance_Ohm, :output_resistance_Ohm), dynamics == :tracking,
            positive_electrical_parameter(time_constant_s, :time_constant_s),
            finite_electrical_parameter(initial_frequency_Hz, :initial_frequency_Hz))
    end
end

"""
    vco_frequency_deviation_Hz(component, input_V)

입력 전압 v_in [V]에서 공칭 주파수와의 편차 Δf(v_lim) [Hz]다 (v_lim = clamp(v_in, v_min, v_max)).
"""
function vco_frequency_deviation_Hz(component::VoltageControlledOscillator, input_V)
    limited_V = ee_clamp(input_V, component.minimum_input_V, component.maximum_input_V)
    if component.tabulated
        voltages = component.input_V_table
        k = clamp(searchsortedlast(voltages, limited_V), 1, length(voltages) - 1)
        fraction = (limited_V - voltages[k]) / (voltages[k + 1] - voltages[k])
        return component.frequency_deviation_Hz_table[k] +
            fraction * (component.frequency_deviation_Hz_table[k + 1] - component.frequency_deviation_Hz_table[k])
    end
    return component.frequency_gain_Hz_V * (limited_V - component.nominal_input_V)
end

port_domains(::VoltageControlledOscillator) = (Electrical, Electrical, Electrical, Electrical)
component_internals(::VoltageControlledOscillator) = 1
component_states(component::VoltageControlledOscillator) = component.tracking ? 2 : 1
initial_states(component::VoltageControlledOscillator) = component.tracking ?
    [0.0, component.initial_frequency_Hz - component.nominal_frequency_Hz] : [0.0]
has_state_dependent_coefficients(::VoltageControlledOscillator) = true

@inline vco_angle_rad(component::VoltageControlledOscillator, view, point) =
    2pi * component.nominal_frequency_Hz * point.t + state(point, view, 1)

@inline function evaluate!(residual, jacobian, component::VoltageControlledOscillator, view, point, mode)
    if component.input_conductance_S > 0
        ee_stamp_branch!(residual, jacobian, view, point, 1, 2, component.input_conductance_S)
    end
    # i는 2+로 들어가는 전류 = −i_out: v_out = A sin θ + R_out i.
    ee_stamp_voltage_branch!(residual, jacobian, view, point, 3, 4, 1,
        component.amplitude_V * sin(vco_angle_rad(component, view, point)), component.output_resistance_Ohm)
    return nothing
end

@inline function time_derivative!(rate, component::VoltageControlledOscillator, view, point, mode)
    # 잔차 v_out − A sin θ − R i의 명시적 시간 편미분은 −A cos θ · 2π f_nom이다.
    return add_equation!(rate, view, 1, -component.amplitude_V * cos(vco_angle_rad(component, view, point)) *
        2pi * component.nominal_frequency_Hz)
end

@inline function state_derivatives!(dx, component::VoltageControlledOscillator, view, point, mode)
    target_Hz = vco_frequency_deviation_Hz(component, across(point, view, 1) - across(point, view, 2))
    if component.tracking
        deviation_Hz = state(point, view, 2)
        dx[view.states[1]] = 2pi * deviation_Hz
        dx[view.states[2]] = (target_Hz - deviation_Hz) / component.time_constant_s
    else
        dx[view.states[1]] = 2pi * target_Hz
    end
    return nothing
end

"""
    ControlledPWMVoltage(; input=:electrical, frequency_Hz=1000, delay_s=0, pulse_width_offset_s=0,
        minimum_pulse_width_s=0, simulation_mode=:pwm, input_zero_duty_V=0, input_full_duty_V=5,
        input_zero_duty=0, input_full_duty=1, amplitude_V=5)

Controlled PWM Voltage다. input = :electrical이면 포트 (ref+, ref−, PWM, REF), :signal이면 포트 (PWM, REF)와
입력 신호 u 하나다. REF는 기준에 묶이지 않은 0 V 기준이다. 듀티 비

    D = (v_ref − V₀)/(V₁₀₀ − V₀)   또는   D = (u − u₀)/(u₁₀₀ − u₀),   w = clamp(D + Δt_w f, 0, 1)

이다 (Δt_w는 펄스 폭 오프셋). :averaged이면 v_PWM − v_REF = A clamp(D, 0, 1)이다. :pwm이면 t ≥ t_d에서
주기 T = 1/f마다 시작이 HIGH이고, 위상 s = frac((t − t_d)/T)가 w보다 작을 때 HIGH (A), 아니면 0이다.

가정: 듀티 비는 주기 첫머리에 표본으로 잡지 않고 반송파 비교 (자연 표본화)로 매 순간 비교한다. 펄스 폭 w T가
최소 펄스 폭보다 짧으면 그 펄스를 내지 않는다. 펄스 끝과 주기 시작의 감시 함수는
각각 b = w, 0에서 가장 가까운 경계 tₖ = t_d + (k + b) T까지의 차이 (−1)ᵏ(t − tₖ)다.
경계에서는 새 구간의 부호를 쓴다. 지연 끝은 g₃ = t_d − t로 찾는다.
"""
struct ControlledPWMVoltage <: Component
    signal_input::Bool
    frequency_Hz::Float64
    delay_s::Float64
    pulse_width_offset_s::Float64
    minimum_pulse_width_s::Float64
    averaged::Bool
    zero_duty::Float64
    full_duty::Float64
    amplitude_V::Float64

    function ControlledPWMVoltage(; input=:electrical, frequency_Hz=1000, delay_s=0, pulse_width_offset_s=0,
            minimum_pulse_width_s=0, simulation_mode=:pwm, input_zero_duty_V=0, input_full_duty_V=5,
            input_zero_duty=0, input_full_duty=1, amplitude_V=5)
        if input != :electrical && input != :signal
            throw(ArgumentError("input must be :electrical or :signal"))
        end
        if simulation_mode != :pwm && simulation_mode != :averaged
            throw(ArgumentError("simulation_mode must be :pwm or :averaged"))
        end
        zero_duty = input == :signal ? input_zero_duty : input_zero_duty_V
        full_duty = input == :signal ? input_full_duty : input_full_duty_V
        zero_duty = finite_electrical_parameter(zero_duty, :input_zero_duty)
        full_duty = finite_electrical_parameter(full_duty, :input_full_duty)
        if zero_duty == full_duty
            throw(ArgumentError("inputs for 0% and 100% duty cycle must differ"))
        end
        return new(input == :signal, positive_electrical_parameter(frequency_Hz, :frequency_Hz),
            ee_nonnegative_parameter(delay_s, :delay_s), finite_electrical_parameter(pulse_width_offset_s,
            :pulse_width_offset_s), ee_nonnegative_parameter(minimum_pulse_width_s, :minimum_pulse_width_s),
            simulation_mode == :averaged, zero_duty, full_duty, finite_electrical_parameter(amplitude_V, :amplitude_V))
    end
end

ee_pwm_output_ports(component::ControlledPWMVoltage) = component.signal_input ? (1, 2) : (3, 4)

port_domains(component::ControlledPWMVoltage) = component.signal_input ? (Electrical, Electrical) :
    (Electrical, Electrical, Electrical, Electrical)
component_inputs(component::ControlledPWMVoltage) = component.signal_input ? 1 : 0
component_internals(::ControlledPWMVoltage) = 1
component_guards(component::ControlledPWMVoltage) = component.averaged ? 0 : 3
guard_directions(component::ControlledPWMVoltage) = component.averaged ? () : (0, 0, 0)
is_linear(::ControlledPWMVoltage) = false

"""
    pwm_duty_cycle(component, command)

입력 command (v_ref [V] 또는 u)에서 듀티 비 D (자르지 않음)와 그 기울기 dD/d command다.
"""
function pwm_duty_cycle(component::ControlledPWMVoltage, command)
    span = component.full_duty - component.zero_duty
    return (command - component.zero_duty) / span, 1 / span
end

@inline function ee_pwm_command(component::ControlledPWMVoltage, view, point)
    if component.signal_input
        return input(point, view, 1)
    end
    return across(point, view, 1) - across(point, view, 2)
end

# 펄스 폭 비 w = clamp(D + Δt_w f, 0, 1). 최소 펄스 폭보다 짧으면 0.
@inline function ee_pwm_width_fraction(component::ControlledPWMVoltage, view, point)
    duty, _ = pwm_duty_cycle(component, ee_pwm_command(component, view, point))
    width = ee_clamp(duty + component.pulse_width_offset_s * component.frequency_Hz, 0.0, 1.0)
    if width / component.frequency_Hz < component.minimum_pulse_width_s
        return 0.0
    end
    return width
end

# 시각 t에서 펄스가 HIGH인지 (주기 시작에서 HIGH, 위상이 w에 이르면 LOW).
function ee_pwm_high(component::ControlledPWMVoltage, view, point)
    if point.t < component.delay_s
        return false
    end
    cycles = (point.t - component.delay_s) * component.frequency_Hz
    return cycles - floor(cycles) < ee_pwm_width_fraction(component, view, point)
end

initial_mode(::ControlledPWMVoltage) = 0
settled_mode(component::ControlledPWMVoltage, view, point, mode) = ee_pwm_high(component, view, point) ? 1 : 0

# 사건 점은 경계 바로 앞일 수 있으므로 감시 함수마다 바뀔 값을 정한다: 펄스 끝 → LOW, 주기 시작과 지연 끝 → HIGH
# (w > 0일 때, 지연 뒤).
function next_mode(component::ControlledPWMVoltage, mode, guard, view, point)
    if guard == 1
        return 0
    end
    # 지연 전의 주기 경계 (g₂ 교차)는 무시한다. 지연 끝 (g₃)은 주기 시작과 같다.
    if guard == 2 && (point.t - component.delay_s) * component.frequency_Hz < -0.5
        return 0
    end
    return ee_pwm_width_fraction(component, view, point) > 0 ? 1 : 0
end

# 가장 가까운 k번째 경계까지의 시간차다. 삼각파의 부호는 sin(π(위상 - 폭))과 같다.
# 경계와 정확히 같은 시각은 새 구간에 속한다. 폭이 양수이면 시작에서 켜지고 끝에서 꺼진다.
# 정수 주기에서 sin(πk)의 반올림 잔차로 전환이 늦어지는 것을 피한다.
@inline function ee_pwm_phase_guard(t, component, cycles, width)
    period_index = round(cycles - width)
    frequency_Hz = component.frequency_Hz
    edge_cycles = period_index + width
    if iszero(edge_cycles)
        edge_s = component.delay_s
    else
        edge_s = muladd(component.delay_s, frequency_Hz, edge_cycles) / frequency_Hz
    end
    difference_s = t - edge_s
    if iszero(difference_s)
        difference_s = eps(t)
    end
    return iseven(period_index) ? difference_s : -difference_s
end

# 시각의 두 반올림이 같은 경계의 양쪽에 걸쳤는지 판정한다. 이전 구간을 이미
# 벗어났으면 다시 뒤집지 않는다. 100% 듀티에서는 지연이 끝날 때만 켠다.
function boundary_pwm_mode(component, fraction, t, mode)
    if fraction <= 0 || t < component.delay_s
        return mode
    end
    frequency_Hz = component.frequency_Hz
    if fraction >= 1
        if t == component.delay_s
            return 1
        end
        return mode
    end
    if 8 * eps(t) * frequency_Hz >= min(fraction, 1 - fraction)
        return mode
    end
    cycles = (t - component.delay_s) * frequency_Hz
    width = iszero(mode) ? 0.0 : fraction
    difference_s = ee_pwm_phase_guard(t, component, cycles, width)
    if abs(difference_s) <= 2 * eps(t)
        return 1 - mode
    end
    return mode
end

@inline function guards!(values, component::ControlledPWMVoltage, view, point, mode)
    if component.averaged
        return nothing
    end
    cycles = (point.t - component.delay_s) * component.frequency_Hz
    width = ee_pwm_width_fraction(component, view, point)
    values[view.guards[1]] = ee_pwm_phase_guard(point.t, component, cycles, width)
    values[view.guards[2]] = ee_pwm_phase_guard(point.t, component, cycles, 0.0)
    values[view.guards[3]] = component.delay_s - point.t
    return nothing
end

@inline function evaluate!(residual, jacobian, component::ControlledPWMVoltage, view, point, mode)
    pos, neg = ee_pwm_output_ports(component)
    if component.averaged
        duty, slope = pwm_duty_cycle(component, ee_pwm_command(component, view, point))
        value_V = component.amplitude_V * ee_clamp(duty, 0.0, 1.0)
        ee_stamp_voltage_branch!(residual, jacobian, view, point, pos, neg, 1, value_V, 0.0)
        if 0 < duty < 1 && !component.signal_input
            row = view.internals[1]
            add_jacobian!(jacobian, row, port_node(view, 1), -component.amplitude_V * slope)
            add_jacobian!(jacobian, row, port_node(view, 2), component.amplitude_V * slope)
        end
        return nothing
    end
    value_V = mode == 1 ? component.amplitude_V : 0.0
    ee_stamp_voltage_branch!(residual, jacobian, view, point, pos, neg, 1, value_V, 0.0)
    return nothing
end
