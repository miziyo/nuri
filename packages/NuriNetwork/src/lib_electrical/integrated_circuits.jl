# 작업 305a: Finite-Gain Op-Amp, Band-Limited Op-Amp, Multiplier, Comparator.
#
# 식 출처는 MathWorks 문서 (ee_lib 원본은 암호화 .sscp)다. 출력 전압은 기준 (0 V)에 대한 값이다.
# 문서에 없는 것 (가정): 출력 제한은 무부하 출력의 딱딱한 자르기 clamp(v, V_min, V_max)이고, 띠 제한 상태는
# 제한 없이 움직인다 (출력만 자른다). 기울기 제한은 상태 변화율을 ±V̇로 자른다.

@inline ee_clamp(value, low, high) = min(max(value, low), high)

# 자른 값과 그 기울기 (경계 밖이면 0).
@inline function ee_clamp_with_slope(value, low, high)
    if value < low
        return low, 0.0
    elseif value > high
        return high, 0.0
    end
    return value, 1.0
end

# 출력 포트 out: v_out − v_nl + R_out i = 0. 내부 미지수 i는 out에서 바깥으로 나가는 전류다.
# v_nl의 대수 미지수에 대한 편미분은 호출한 쪽이 더한다.
@inline function ee_stamp_output_stage!(residual, jacobian, view, point, port, k, no_load_V, resistance_Ohm)
    current_A = internal(point, view, k)
    add_flow!(residual, view, port, -current_A)
    add_jacobian!(jacobian, port_node(view, port), view.internals[k], -1.0)
    add_equation!(residual, view, k, across(point, view, port) - no_load_V + resistance_Ohm * current_A)
    add_jacobian!(jacobian, view.internals[k], port_node(view, port), 1.0)
    add_jacobian!(jacobian, view.internals[k], view.internals[k], resistance_Ohm)
    return nothing
end

function ee_check_output_range(minimum_V, maximum_V)
    minimum_V = finite_electrical_parameter(minimum_V, :minimum_output_V)
    maximum_V = finite_electrical_parameter(maximum_V, :maximum_output_V)
    if minimum_V >= maximum_V
        throw(ArgumentError("minimum_output_V must be less than maximum_output_V"))
    end
    return minimum_V, maximum_V
end

"""
    FiniteGainOpAmp(; gain=1000, input_resistance_Ohm=1e6, output_resistance_Ohm=100, minimum_output_V=-15,
                    maximum_output_V=15)

Finite-Gain Op-Amp다. 포트 (+, −, out).

    i_in = (v₊ − v₋)/R_in,   v_out = clamp(A (v₊ − v₋), V_min, V_max) − R_out i_out

i_out은 out에서 바깥으로 나가는 전류다. 잡음 선택지는 없다.
"""
struct FiniteGainOpAmp <: Component
    gain::Float64
    input_conductance_S::Float64
    output_resistance_Ohm::Float64
    minimum_output_V::Float64
    maximum_output_V::Float64
end

function FiniteGainOpAmp(; gain=1000, input_resistance_Ohm=1e6, output_resistance_Ohm=100, minimum_output_V=-15,
        maximum_output_V=15)
    minimum_V, maximum_V = ee_check_output_range(minimum_output_V, maximum_output_V)
    return FiniteGainOpAmp(positive_electrical_parameter(gain, :gain),
        1 / positive_electrical_parameter(input_resistance_Ohm, :input_resistance_Ohm),
        ee_nonnegative_parameter(output_resistance_Ohm, :output_resistance_Ohm), minimum_V, maximum_V)
end

port_domains(::FiniteGainOpAmp) = (Electrical, Electrical, Electrical)
component_internals(::FiniteGainOpAmp) = 1
is_linear(::FiniteGainOpAmp) = false

@inline function evaluate!(residual, jacobian, component::FiniteGainOpAmp, view, point, mode)
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, component.input_conductance_S)
    input_V = across_difference(point, view)
    no_load_V, slope = ee_clamp_with_slope(component.gain * input_V, component.minimum_output_V,
        component.maximum_output_V)
    ee_stamp_output_stage!(residual, jacobian, view, point, 3, 1, no_load_V, component.output_resistance_Ohm)
    # −∂v_nl/∂v₊ = −A s, −∂v_nl/∂v₋ = +A s (s = 1이면 선형 구간, 0이면 포화).
    row = view.internals[1]
    add_jacobian!(jacobian, row, port_node(view, 1), -component.gain * slope)
    add_jacobian!(jacobian, row, port_node(view, 2), component.gain * slope)
    return nothing
end

"""
    BandLimitedOpAmp(; gain=1000, input_resistance_Ohm=1e6, output_resistance_Ohm=100, minimum_output_V=-15,
                     maximum_output_V=15, slew_rate_V_s=1000, bandwidth_Hz=1e5, initial_output_V=0)

Band-Limited Op-Amp다. 포트 (+, −, out). 상태 x는 무부하 출력 전압이다:

    dx/dt = clamp(2π f (A (v₊ − v₋) − x), −V̇, V̇),   v_out = clamp(x, V_min, V_max) − R_out i_out

i_in = (v₊ − v₋)/R_in. 처음 x는 initial_output_V다.
"""
struct BandLimitedOpAmp <: Component
    gain::Float64
    input_conductance_S::Float64
    output_resistance_Ohm::Float64
    minimum_output_V::Float64
    maximum_output_V::Float64
    slew_rate_V_s::Float64
    angular_bandwidth_rad_s::Float64
    initial_output_V::Float64
end

function BandLimitedOpAmp(; gain=1000, input_resistance_Ohm=1e6, output_resistance_Ohm=100, minimum_output_V=-15,
        maximum_output_V=15, slew_rate_V_s=1000, bandwidth_Hz=1e5, initial_output_V=0)
    minimum_V, maximum_V = ee_check_output_range(minimum_output_V, maximum_output_V)
    return BandLimitedOpAmp(positive_electrical_parameter(gain, :gain),
        1 / positive_electrical_parameter(input_resistance_Ohm, :input_resistance_Ohm),
        ee_nonnegative_parameter(output_resistance_Ohm, :output_resistance_Ohm), minimum_V, maximum_V,
        positive_electrical_parameter(slew_rate_V_s, :slew_rate_V_s),
        2pi * positive_electrical_parameter(bandwidth_Hz, :bandwidth_Hz),
        finite_electrical_parameter(initial_output_V, :initial_output_V))
end

port_domains(::BandLimitedOpAmp) = (Electrical, Electrical, Electrical)
component_internals(::BandLimitedOpAmp) = 1
component_states(::BandLimitedOpAmp) = 1
initial_states(component::BandLimitedOpAmp) = [component.initial_output_V]
has_state_dependent_coefficients(::BandLimitedOpAmp) = true

# 띠 제한 출력 단: v_out = clamp(x, V_min, V_max) − R_out i (x는 상태라 대수 미지수 편미분은 출력 단 것뿐이다).
@inline function ee_stamp_band_limited_output!(residual, jacobian, view, point, port, k, component)
    no_load_V = ee_clamp(state(point, view, 1), component.minimum_output_V, component.maximum_output_V)
    ee_stamp_output_stage!(residual, jacobian, view, point, port, k, no_load_V, component.output_resistance_Ohm)
    return nothing
end

@inline function ee_band_limited_rate(component, demand_V, state_V)
    return ee_clamp(component.angular_bandwidth_rad_s * (demand_V - state_V), -component.slew_rate_V_s,
        component.slew_rate_V_s)
end

@inline function evaluate!(residual, jacobian, component::BandLimitedOpAmp, view, point, mode)
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, component.input_conductance_S)
    ee_stamp_band_limited_output!(residual, jacobian, view, point, 3, 1, component)
    return nothing
end

@inline function state_derivatives!(dx, component::BandLimitedOpAmp, view, point, mode)
    demand_V = component.gain * across_difference(point, view)
    dx[view.states[1]] = ee_band_limited_rate(component, demand_V, state(point, view, 1))
    return nothing
end

"""
    EEMultiplier(; scaling_V=10, gain=3000, input_resistance_Ohm=10e6, differential_range_V=10,
               output_resistance_Ohm=0.1, minimum_output_V=-11, maximum_output_V=11, slew_rate_V_s=20e6,
               bandwidth_Hz=1e6, initial_output_V=0)

Multiplier다. 포트 (X1, X2, Y1, Y2, Z1, Z2, out). 차동 입력마다 R_in이 있고, 차동 전압은 ±V_diff로 자른다.
내부 띠 제한 연산 증폭기의 요구 값과 상태 x는

    u = A [X Y/K − Z],   dx/dt = clamp(2π f (u − x), −V̇, V̇),   v_out = clamp(x, V_min, V_max) − R_out i_out

이다 (X = clamp(X1 − X2, ±V_diff) 등).
"""
struct EEMultiplier <: Component
    scaling_V::Float64
    differential_range_V::Float64
    gain::Float64
    input_conductance_S::Float64
    output_resistance_Ohm::Float64
    minimum_output_V::Float64
    maximum_output_V::Float64
    slew_rate_V_s::Float64
    angular_bandwidth_rad_s::Float64
    initial_output_V::Float64
end

function EEMultiplier(; scaling_V=10, gain=3000, input_resistance_Ohm=10e6, differential_range_V=10,
        output_resistance_Ohm=0.1, minimum_output_V=-11, maximum_output_V=11, slew_rate_V_s=20e6, bandwidth_Hz=1e6,
        initial_output_V=0)
    minimum_V, maximum_V = ee_check_output_range(minimum_output_V, maximum_output_V)
    return EEMultiplier(positive_electrical_parameter(scaling_V, :scaling_V),
        positive_electrical_parameter(differential_range_V, :differential_range_V),
        positive_electrical_parameter(gain, :gain),
        1 / positive_electrical_parameter(input_resistance_Ohm, :input_resistance_Ohm),
        ee_nonnegative_parameter(output_resistance_Ohm, :output_resistance_Ohm), minimum_V, maximum_V,
        positive_electrical_parameter(slew_rate_V_s, :slew_rate_V_s),
        2pi * positive_electrical_parameter(bandwidth_Hz, :bandwidth_Hz),
        finite_electrical_parameter(initial_output_V, :initial_output_V))
end

port_domains(::EEMultiplier) = ntuple(_ -> Electrical, 7)
component_internals(::EEMultiplier) = 1
component_states(::EEMultiplier) = 1
initial_states(component::EEMultiplier) = [component.initial_output_V]
has_state_dependent_coefficients(::EEMultiplier) = true

"""
    multiplier_demand_V(component, x_V, y_V, z_V)

Multiplier 내부 증폭기의 요구 값 u = A [X Y/K − Z] [V]. X, Y, Z는 ±V_diff로 자른 차동 전압이다.
"""
function multiplier_demand_V(component::EEMultiplier, x_V, y_V, z_V)
    limit_V = component.differential_range_V
    x_V = ee_clamp(x_V, -limit_V, limit_V)
    y_V = ee_clamp(y_V, -limit_V, limit_V)
    z_V = ee_clamp(z_V, -limit_V, limit_V)
    return component.gain * (x_V * y_V / component.scaling_V - z_V)
end

@inline function evaluate!(residual, jacobian, component::EEMultiplier, view, point, mode)
    ee_stamp_branch!(residual, jacobian, view, point, 1, 2, component.input_conductance_S)
    ee_stamp_branch!(residual, jacobian, view, point, 3, 4, component.input_conductance_S)
    ee_stamp_branch!(residual, jacobian, view, point, 5, 6, component.input_conductance_S)
    ee_stamp_band_limited_output!(residual, jacobian, view, point, 7, 1, component)
    return nothing
end

@inline function state_derivatives!(dx, component::EEMultiplier, view, point, mode)
    x_V = across(point, view, 1) - across(point, view, 2)
    y_V = across(point, view, 3) - across(point, view, 4)
    z_V = across(point, view, 5) - across(point, view, 6)
    demand_V = multiplier_demand_V(component, x_V, y_V, z_V)
    dx[view.states[1]] = ee_band_limited_rate(component, demand_V, state(point, view, 1))
    return nothing
end

"""
    EEComparator(; threshold_V=5e-3, low_output_V=0, high_output_V=5, output_resistance_Ohm=50)

Comparator다. 포트 (+, −, out). 입력 저항은 무한대다. v₊ − v₋ > V_th이면 모드 1 (출력 V_OH), 아니면 모드 0
(V_OL)이고 v_out = V_mode − R_out i_out이다. 감시 함수는 `threshold_guard`다.
입력 용량과 전파 지연은 0만 지원한다.
"""
struct EEComparator <: Component
    threshold_V::Float64
    low_output_V::Float64
    high_output_V::Float64
    output_resistance_Ohm::Float64
end

function EEComparator(; threshold_V=5e-3, low_output_V=0, high_output_V=5, output_resistance_Ohm=50)
    low_V = finite_electrical_parameter(low_output_V, :low_output_V)
    high_V = finite_electrical_parameter(high_output_V, :high_output_V)
    if low_V >= high_V
        throw(ArgumentError("low_output_V must be less than high_output_V"))
    end
    return EEComparator(finite_electrical_parameter(threshold_V, :threshold_V), low_V, high_V,
        ee_nonnegative_parameter(output_resistance_Ohm, :output_resistance_Ohm))
end

port_domains(::EEComparator) = (Electrical, Electrical, Electrical)
component_internals(::EEComparator) = 1
component_guards(::EEComparator) = 1
guard_directions(::EEComparator) = (1,)
crosses_from_rest(::EEComparator) = true
next_mode(::EEComparator, mode, guard) = 1 - mode

settled_mode(component::EEComparator, view, point, mode) =
    across_difference(point, view) > component.threshold_V ? 1 : 0

@inline function guards!(values, component::EEComparator, view, point, mode)
    values[view.guards[1]] = threshold_guard(across_difference(point, view) - component.threshold_V, mode == 1)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::EEComparator, view, point, mode)
    no_load_V = mode == 1 ? component.high_output_V : component.low_output_V
    ee_stamp_output_stage!(residual, jacobian, view, point, 3, 1, no_load_V, component.output_resistance_Ohm)
    return nothing
end
