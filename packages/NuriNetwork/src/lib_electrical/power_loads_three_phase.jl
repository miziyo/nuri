# 작업 311j: Constant Power Load (Three-Phase), Dynamic Load (Three-Phase) (Passive).
#
# 식 출처: MathWorks 문서 (constantpowerloadthreephase, dynamicloadthreephase). 교류 전압 측정 거르기와 d·q 전류
# 식은 311i AC-DC Converter (Three-Phase) 문서의 식과 같은 꼴로 둔다 (가정, 아래 docstring).

"""
    ConstantPowerLoadThreePhase(; active_power_W=1e3, reactive_power_VAr=0, rated_frequency_Hz=60,
        minimum_voltage_V=100, voltage_time_constant_s=0.01, initial_voltage_V=200, initial_angle_deg=0,
        parasitic_conductance_S=1e-6)

Constant Power Load (Three-Phase)다. 포트 (a, b, c), 중성점 없음. P, Q는 매개변수다. 식은
[`DynamicLoadThreePhase`](@ref)와 같다.
"""
struct ConstantPowerLoadThreePhase <: Component
    active_power_W::Float64
    reactive_power_VAr::Float64
    angular_frequency_rad_s::Float64
    minimum_peak_squared_V2::Float64
    voltage_time_constant_s::Float64
    initial_d_V::Float64
    initial_q_V::Float64
    parasitic_conductance_S::Float64
end

"""
    DynamicLoadThreePhase(; rated_frequency_Hz=60, minimum_voltage_V=100, voltage_time_constant_s=0.01,
        initial_voltage_V=200, initial_angle_deg=0, parasitic_conductance_S=0)

Dynamic Load (Three-Phase)다. 포트 (a, b, c)와 입력 신호 (P [W], Q [VAr]).

    θ = 2π F_rated t,   θ_a = θ, θ_b = θ − 120°, θ_c = θ + 120°
    v_d = (2/3) Σ sin θ_k v_k,   v_q = (2/3) Σ cos θ_k v_k,   τ dv_dx/dt + v_dx = v_d,   τ dv_qx/dt + v_qx = v_q
    W = max(v_dx² + v_qx², (2/3) V_min²)
    i_d = (2/3)(P v_dx + Q v_qx)/W,   i_q = (2/3)(P v_qx − Q v_dx)/W
    i_k = sin θ_k i_d + cos θ_k i_q + G v_k   (상 포트로 들어가는 전류)

V_min, V_init은 선간 실효값이다. 상 진폭 √(v_dx² + v_qx²)이 √(2/3) V_min보다 크면 소비 전력이 (P, Q)이고, 그 아래면
문서의 일정 임피던스 R = V_min² P/(P² + Q²), X = V_min² Q/(P² + Q²)와 같은 전력 (P, Q)·V²/V_min²이다.
시작 상태는 v_dx = V̂ cos φ₀, v_qx = V̂ sin φ₀ (V̂ = √(2/3) V_init)이다.

가정 (문서에 식이 없음): 전압 측정은 311i와 같은 d·q 1차 거르기이고, 일정 임피던스 영역도 같은 거른 전압을 쓴다.
기생 컨덕턴스 G는 상마다 접지로 둔다. 없는 선택지: 개방 고장, 합성 3상 포트.
"""
struct DynamicLoadThreePhase <: Component
    angular_frequency_rad_s::Float64
    minimum_peak_squared_V2::Float64
    voltage_time_constant_s::Float64
    initial_d_V::Float64
    initial_q_V::Float64
    parasitic_conductance_S::Float64
end

const EEPowerLoadThreePhase = Union{ConstantPowerLoadThreePhase, DynamicLoadThreePhase}

# 공통 매개변수 (ω, (2/3) V_min², τ, v_dx0, v_qx0, G)를 검사해 돌려준다.
function ee_power_load_settings(rated_frequency_Hz, minimum_voltage_V, voltage_time_constant_s, initial_voltage_V,
        initial_angle_deg, parasitic_conductance_S)
    minimum_V = positive_electrical_parameter(minimum_voltage_V, :minimum_voltage_V)
    initial_V = positive_electrical_parameter(initial_voltage_V, :initial_voltage_V)
    angle_rad = deg2rad(finite_electrical_parameter(initial_angle_deg, :initial_angle_deg))
    peak_V = sqrt(2 / 3) * initial_V
    return (2pi * positive_electrical_parameter(rated_frequency_Hz, :rated_frequency_Hz), 2 / 3 * minimum_V^2,
        positive_electrical_parameter(voltage_time_constant_s, :voltage_time_constant_s), peak_V * cos(angle_rad),
        peak_V * sin(angle_rad), ee_nonnegative_parameter(parasitic_conductance_S, :parasitic_conductance_S))
end

function ConstantPowerLoadThreePhase(; active_power_W=1e3, reactive_power_VAr=0, rated_frequency_Hz=60,
        minimum_voltage_V=100, voltage_time_constant_s=0.01, initial_voltage_V=200, initial_angle_deg=0,
        parasitic_conductance_S=1e-6)
    settings = ee_power_load_settings(rated_frequency_Hz, minimum_voltage_V, voltage_time_constant_s,
        initial_voltage_V, initial_angle_deg, parasitic_conductance_S)
    return ConstantPowerLoadThreePhase(finite_electrical_parameter(active_power_W, :active_power_W),
        finite_electrical_parameter(reactive_power_VAr, :reactive_power_VAr), settings...)
end

function DynamicLoadThreePhase(; rated_frequency_Hz=60, minimum_voltage_V=100, voltage_time_constant_s=0.01,
        initial_voltage_V=200, initial_angle_deg=0, parasitic_conductance_S=0)
    settings = ee_power_load_settings(rated_frequency_Hz, minimum_voltage_V, voltage_time_constant_s,
        initial_voltage_V, initial_angle_deg, parasitic_conductance_S)
    return DynamicLoadThreePhase(settings...)
end

port_domains(::EEPowerLoadThreePhase) = (Electrical, Electrical, Electrical)
component_inputs(::DynamicLoadThreePhase) = 2
component_states(::EEPowerLoadThreePhase) = 2
is_linear(::EEPowerLoadThreePhase) = false
initial_states(component::EEPowerLoadThreePhase) = [component.initial_d_V, component.initial_q_V]

ee_load_powers(component::ConstantPowerLoadThreePhase, view, point) =
    (component.active_power_W, component.reactive_power_VAr)
ee_load_powers(::DynamicLoadThreePhase, view, point) = (input(point, view, 1), input(point, view, 2))

@inline ee_load_angle(component::EEPowerLoadThreePhase, t, k) =
    component.angular_frequency_rad_s * t + ee_phase_offset_rad(k)

# (i_d, i_q) [A].
@inline function ee_load_dq_currents(component::EEPowerLoadThreePhase, view, point)
    d_V = state(point, view, 1)
    q_V = state(point, view, 2)
    active_W, reactive_VAr = ee_load_powers(component, view, point)
    denominator = max(d_V^2 + q_V^2, component.minimum_peak_squared_V2)
    d_A = 2 / 3 * (active_W * d_V + reactive_VAr * q_V) / denominator
    q_A = 2 / 3 * (active_W * q_V - reactive_VAr * d_V) / denominator
    return d_A, q_A
end

@inline function evaluate!(residual, jacobian, component::EEPowerLoadThreePhase, view, point, mode)
    d_A, q_A = ee_load_dq_currents(component, view, point)
    for k in 1:3
        angle = ee_load_angle(component, point.t, k)
        add_flow!(residual, view, k, sin(angle) * d_A + cos(angle) * q_A)
        # 기생 컨덕턴스 (상에서 접지로).
        add_flow!(residual, view, k, component.parasitic_conductance_S * across(point, view, k))
        add_jacobian!(jacobian, port_node(view, k), port_node(view, k), component.parasitic_conductance_S)
    end
    return nothing
end

@inline function time_derivative!(rate, component::EEPowerLoadThreePhase, view, point, mode)
    d_A, q_A = ee_load_dq_currents(component, view, point)
    for k in 1:3
        angle = ee_load_angle(component, point.t, k)
        add_flow!(rate, view, k, component.angular_frequency_rad_s * (cos(angle) * d_A - sin(angle) * q_A))
    end
    return nothing
end

@inline function state_derivatives!(dx, component::EEPowerLoadThreePhase, view, point, mode)
    d_V = 0.0
    q_V = 0.0
    for k in 1:3
        angle = ee_load_angle(component, point.t, k)
        d_V += sin(angle) * across(point, view, k)
        q_V += cos(angle) * across(point, view, k)
    end
    dx[view.states[1]] = (2 / 3 * d_V - state(point, view, 1)) / component.voltage_time_constant_s
    dx[view.states[2]] = (2 / 3 * q_V - state(point, view, 2)) / component.voltage_time_constant_s
    return nothing
end
