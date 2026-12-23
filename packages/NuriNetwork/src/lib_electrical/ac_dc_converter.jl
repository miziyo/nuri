# 작업 311i: AC-DC Converter (Three-Phase) 행동 (평균) 모델.

const EE_ACDC_DYNAMICS = (:none, :time_constant)

"""
    ACDCConverterThreePhase(; droop_V_per_A=1, dc_dynamics=:none, dc_time_constant_s=0.02,
        initial_dc_voltage_V=100, rated_frequency_Hz=60, minimum_ac_voltage_V=80, ac_time_constant_s=0.01,
        initial_ac_voltage_V=100, initial_ac_angle_deg=0, power_dynamics=:time_constant,
        power_time_constant_s=0.01, initial_power_W=1e3, parasitic_conductance_S=1e-6)

AC-DC Converter (Three-Phase)다. 포트 (a, b, c, +, −)와 입력 신호 V_ref [V] 하나. 스위칭을 풀지 않는 행동 모델이다.

    직류: V_DC = V_ref − D I_DC  (dc_dynamics = :none)
          τ_DC dV_DC/dt + V_DC = V_ref − D I_DC  (:time_constant),   P_DC = V_DC I_DC
    전력: P_AC = P_DC  (power_dynamics = :none),   τ_P dP_AC/dt + P_AC = P_DC  (:time_constant)
    θ = 2π F_rated t,   θ_a = θ, θ_b = θ − 120°, θ_c = θ + 120°
    v_d = (2/3) Σ sin θ_k v_k,   v_q = (2/3) Σ cos θ_k v_k,   τ_AC dv_dx/dt + v_dx = v_d,   τ_AC dv_qx/dt + v_qx = v_q
    i_d = (2/3) P_AC v_dx/(v_dx² + v_qx²),   i_q = (2/3) P_AC v_qx/(v_dx² + v_qx²)
    i_k = sin θ_k i_d + cos θ_k i_q   (상 포트로 들어가는 전류)

I_DC는 + 포트에서 나가 − 포트로 들어오는 전류 (내부 미지수)다. 손실은 없다 (문서). 상태는
[v_dx, v_qx, (P_AC), (V_DC)]이고 시작값은 v_dx = V̂ cos φ₀, v_qx = V̂ sin φ₀ (V̂ = √(2/3) V_init, 선간 실효값에서
상 진폭), P_AC = initial_power_W, V_DC = initial_dc_voltage_V다.

기생 컨덕턴스 G는 교류 a, b, c 포트에서 접지로 있다 (i_k에 G v_k를 더함, 직류 식에는 없음).
PC Simscape (R2026a) 비교로 확인했다 (A1, A2 4e-12).

최소 교류 전압: Simscape는 거르기 전 교류 선간 실효값이 V_min 이하이면 풀이를 오류로 멈춘다. Nuri는 멈추지 않고
분모 v_dx² + v_qx²를 (√(2/3) V_min)²로 아래를 자른다 (블록에 없는 확장, 0 나누기 방지).
"""
struct ACDCConverterThreePhase <: Component
    droop_V_per_A::Float64
    dc_dynamic::Bool
    dc_time_constant_s::Float64
    initial_dc_voltage_V::Float64
    angular_frequency_rad_s::Float64
    minimum_peak_squared_V2::Float64
    ac_time_constant_s::Float64
    initial_d_V::Float64
    initial_q_V::Float64
    power_dynamic::Bool
    power_time_constant_s::Float64
    initial_power_W::Float64
    parasitic_conductance_S::Float64

    function ACDCConverterThreePhase(; droop_V_per_A=1, dc_dynamics=:none, dc_time_constant_s=0.02,
            initial_dc_voltage_V=100, rated_frequency_Hz=60, minimum_ac_voltage_V=80, ac_time_constant_s=0.01,
            initial_ac_voltage_V=100, initial_ac_angle_deg=0, power_dynamics=:time_constant,
            power_time_constant_s=0.01, initial_power_W=1e3, parasitic_conductance_S=1e-6)
        if dc_dynamics ∉ EE_ACDC_DYNAMICS
            throw(ArgumentError("dc_dynamics must be :none or :time_constant"))
        end
        if power_dynamics ∉ EE_ACDC_DYNAMICS
            throw(ArgumentError("power_dynamics must be :none or :time_constant"))
        end
        minimum_V = positive_electrical_parameter(minimum_ac_voltage_V, :minimum_ac_voltage_V)
        initial_V = positive_electrical_parameter(initial_ac_voltage_V, :initial_ac_voltage_V)
        if initial_V <= minimum_V
            throw(ArgumentError("initial_ac_voltage_V must exceed minimum_ac_voltage_V"))
        end
        angle_rad = deg2rad(finite_electrical_parameter(initial_ac_angle_deg, :initial_ac_angle_deg))
        peak_V = sqrt(2 / 3) * initial_V
        return new(ee_nonnegative_parameter(droop_V_per_A, :droop_V_per_A), dc_dynamics == :time_constant,
            positive_electrical_parameter(dc_time_constant_s, :dc_time_constant_s),
            finite_electrical_parameter(initial_dc_voltage_V, :initial_dc_voltage_V),
            2pi * positive_electrical_parameter(rated_frequency_Hz, :rated_frequency_Hz), 2 / 3 * minimum_V^2,
            positive_electrical_parameter(ac_time_constant_s, :ac_time_constant_s), peak_V * cos(angle_rad),
            peak_V * sin(angle_rad), power_dynamics == :time_constant,
            positive_electrical_parameter(power_time_constant_s, :power_time_constant_s),
            finite_electrical_parameter(initial_power_W, :initial_power_W),
            ee_nonnegative_parameter(parasitic_conductance_S, :parasitic_conductance_S))
    end
end

port_domains(::ACDCConverterThreePhase) = ntuple(_ -> Electrical, 5)
component_inputs(::ACDCConverterThreePhase) = 1
component_internals(::ACDCConverterThreePhase) = 1
component_states(component::ACDCConverterThreePhase) = 2 + component.power_dynamic + component.dc_dynamic
is_linear(::ACDCConverterThreePhase) = false

function initial_states(component::ACDCConverterThreePhase)
    values = [component.initial_d_V, component.initial_q_V]
    if component.power_dynamic
        push!(values, component.initial_power_W)
    end
    if component.dc_dynamic
        push!(values, component.initial_dc_voltage_V)
    end
    return values
end

@inline ee_acdc_angle(component::ACDCConverterThreePhase, t, k) =
    component.angular_frequency_rad_s * t + ee_phase_offset_rad(k)

# i_d/P와 i_q/P (전력당 전류 계수).
@inline function ee_acdc_current_factors(component::ACDCConverterThreePhase, view, point)
    d_V = state(point, view, 1)
    q_V = state(point, view, 2)
    denominator = max(d_V^2 + q_V^2, component.minimum_peak_squared_V2)
    return 2 / 3 * d_V / denominator, 2 / 3 * q_V / denominator
end

@inline function evaluate!(residual, jacobian, component::ACDCConverterThreePhase, view, point, mode)
    current_A = internal(point, view, 1)
    dc_V = across(point, view, 4) - across(point, view, 5)
    row = view.internals[1]
    # 직류 식: v₊ − v₋ − V_DC = 0 (상태) 또는 v₊ − v₋ − (V_ref − D I_DC) = 0.
    if component.dc_dynamic
        add_equation!(residual, view, 1, dc_V - state(point, view, 2 + component.power_dynamic + 1))
    else
        add_equation!(residual, view, 1, dc_V - input(point, view, 1) + component.droop_V_per_A * current_A)
        add_jacobian!(jacobian, row, row, component.droop_V_per_A)
    end
    stamp_across_difference!(jacobian, view, 1, 4, 5)
    # I_DC는 +에서 나가고 −로 들어온다.
    add_flow!(residual, view, 4, -current_A)
    add_flow!(residual, view, 5, current_A)
    stamp_internal_flow!(jacobian, view, 4, 5, 1, -1.0)
    # 기생 컨덕턴스는 교류 a, b, c 포트에서 접지로 (PC Simscape 확인).
    for port in 1:3
        add_flow!(residual, view, port, component.parasitic_conductance_S * across(point, view, port))
        add_jacobian!(jacobian, port_node(view, port), port_node(view, port), component.parasitic_conductance_S)
    end
    # 교류 쪽 상 전류.
    d_factor, q_factor = ee_acdc_current_factors(component, view, point)
    power_W = component.power_dynamic ? state(point, view, 3) : dc_V * current_A
    for k in 1:3
        angle = ee_acdc_angle(component, point.t, k)
        shape = sin(angle) * d_factor + cos(angle) * q_factor
        add_flow!(residual, view, k, shape * power_W)
        if !component.power_dynamic
            node = port_node(view, k)
            add_jacobian!(jacobian, node, port_node(view, 4), shape * current_A)
            add_jacobian!(jacobian, node, port_node(view, 5), -shape * current_A)
            add_jacobian!(jacobian, node, row, shape * dc_V)
        end
    end
    return nothing
end

@inline function time_derivative!(rate, component::ACDCConverterThreePhase, view, point, mode)
    d_factor, q_factor = ee_acdc_current_factors(component, view, point)
    power_W = component.power_dynamic ? state(point, view, 3) :
        (across(point, view, 4) - across(point, view, 5)) * internal(point, view, 1)
    for k in 1:3
        angle = ee_acdc_angle(component, point.t, k)
        add_flow!(rate, view, k,
            component.angular_frequency_rad_s * (cos(angle) * d_factor - sin(angle) * q_factor) * power_W)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::ACDCConverterThreePhase, view, point, mode)
    d_V = 0.0
    q_V = 0.0
    for k in 1:3
        angle = ee_acdc_angle(component, point.t, k)
        phase_V = across(point, view, k)
        d_V += sin(angle) * phase_V
        q_V += cos(angle) * phase_V
    end
    dx[view.states[1]] = (2 / 3 * d_V - state(point, view, 1)) / component.ac_time_constant_s
    dx[view.states[2]] = (2 / 3 * q_V - state(point, view, 2)) / component.ac_time_constant_s
    current_A = internal(point, view, 1)
    dc_V = across(point, view, 4) - across(point, view, 5)
    next = 3
    if component.power_dynamic
        dx[view.states[next]] = (dc_V * current_A - state(point, view, next)) / component.power_time_constant_s
        next += 1
    end
    if component.dc_dynamic
        dx[view.states[next]] = (input(point, view, 1) - component.droop_V_per_A * current_A -
            state(point, view, next)) / component.dc_time_constant_s
    end
    return nothing
end
