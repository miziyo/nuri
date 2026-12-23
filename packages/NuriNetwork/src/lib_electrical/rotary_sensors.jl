# 회전 위치 센서 (Resolver, Incremental Shaft Encoder, Hall-Effect Rotary Encoder, Inductive Rotor Position Sensor)를
# 조립한다. 모두 회전자 R과 케이스 C의 상대 각도 θ [rad]를 첫 상태로 두고 dθ/dt = ω_R − ω_C로 적분한다.
# 센서는 기계 포트에 토크를 주지 않는다.

@inline ee_relative_speed(point, view, rotor_port, case_port) = across(point, view, rotor_port) - across(point, view, case_port)

# 위치량 원천 e₊ − e₋ = value를 포트 (positive, negative)와 내부 미지수 k (+ 포트로 들어가는 전류)로 조립한다.
@inline function ee_stamp_voltage_source!(residual, jacobian, view, point, positive_port, negative_port, k, value)
    current_A = internal(point, view, k)
    add_flow!(residual, view, positive_port, current_A)
    add_flow!(residual, view, negative_port, -current_A)
    stamp_internal_flow!(jacobian, view, positive_port, negative_port, k, 1.0)
    add_equation!(residual, view, k, across(point, view, positive_port) - across(point, view, negative_port) - value)
    stamp_across_difference!(jacobian, view, k, positive_port, negative_port)
    return nothing
end

"""
    Resolver(; parameterization=:ideal, transformation_ratio=0.5, rotor_resistance_Ohm=70, stator_resistance_Ohm=180,
             rotor_reactance_Ohm=100, stator_reactance_Ohm=300, frequency_Hz=10e3, rotor_inductance_H=0.0016,
             stator_inductance_H=0.0048, coupling=0.35, pole_pairs=1)

포트 (p1, p2, R, C, x1, x2, y1, y2)이다. 전류 i_p, i_x, i_y는 p1, x1, y1로 들어간다.

- `:ideal` (동특성 없음): K_x = r cos(Nθ), K_y = r sin(Nθ), v_x = K_x v_p, v_y = K_y v_p, i_p = −(K_x i_x + K_y i_y).
  내부 미지수는 i_x, i_y다.
- `:direct`, `:impedance` (동특성): 상태 (θ, i_p, i_x, i_y)와 M = k √(L_p L_s)로
  v_p = R_p i_p + L_p di_p/dt + M (cos(Nθ) di_x/dt + sin(Nθ) di_y/dt),
  v_x = R_s i_x + L_s di_x/dt + M cos(Nθ) di_p/dt, v_y = R_s i_y + L_s di_y/dt + M sin(Nθ) di_p/dt.
  `:impedance`는 L = X/(2π f)이고, 2차 개방 전압비 r = ωM/|R_p + jX_p|에서 M을 구한다 (추정, Simscape 결과로 확인).
"""
struct Resolver <: Component
    dynamic::Bool
    transformation_ratio::Float64
    rotor_resistance_Ohm::Float64
    stator_resistance_Ohm::Float64
    rotor_inductance_H::Float64
    stator_inductance_H::Float64
    mutual_inductance_H::Float64
    pole_pairs::Float64

    function Resolver(; parameterization=:ideal, transformation_ratio=0.5, rotor_resistance_Ohm=70,
                      stator_resistance_Ohm=180, rotor_reactance_Ohm=100, stator_reactance_Ohm=300, frequency_Hz=10e3,
                      rotor_inductance_H=0.0016, stator_inductance_H=0.0048, coupling=0.35, pole_pairs=1)
        if parameterization ∉ (:ideal, :impedance, :direct)
            throw(ArgumentError("parameterization must be :ideal, :impedance or :direct"))
        end
        transformation_ratio = positive_electrical_parameter(transformation_ratio, :transformation_ratio)
        rotor_resistance_Ohm = ee_nonnegative_parameter(rotor_resistance_Ohm, :rotor_resistance_Ohm)
        stator_resistance_Ohm = ee_nonnegative_parameter(stator_resistance_Ohm, :stator_resistance_Ohm)
        pole_pairs = positive_electrical_parameter(pole_pairs, :pole_pairs)
        if parameterization === :impedance
            angular_frequency_rad_s = 2pi * positive_electrical_parameter(frequency_Hz, :frequency_Hz)
            rotor_reactance_Ohm = positive_electrical_parameter(rotor_reactance_Ohm, :rotor_reactance_Ohm)
            stator_reactance_Ohm = positive_electrical_parameter(stator_reactance_Ohm, :stator_reactance_Ohm)
            rotor_inductance_H = rotor_reactance_Ohm / angular_frequency_rad_s
            stator_inductance_H = stator_reactance_Ohm / angular_frequency_rad_s
            rotor_impedance_Ohm = hypot(rotor_resistance_Ohm, rotor_reactance_Ohm)
            mutual_inductance_H = transformation_ratio * rotor_impedance_Ohm / angular_frequency_rad_s
        else
            rotor_inductance_H = positive_electrical_parameter(rotor_inductance_H, :rotor_inductance_H)
            stator_inductance_H = positive_electrical_parameter(stator_inductance_H, :stator_inductance_H)
            coupling = finite_electrical_parameter(coupling, :coupling)
            if coupling <= 0 || coupling >= 1
                throw(ArgumentError("coupling must be between 0 and 1"))
            end
            mutual_inductance_H = coupling * sqrt(rotor_inductance_H * stator_inductance_H)
        end
        if parameterization !== :ideal && mutual_inductance_H^2 >= rotor_inductance_H * stator_inductance_H
            throw(ArgumentError("coupling must be below 1"))
        end
        return new(parameterization !== :ideal, transformation_ratio, rotor_resistance_Ohm, stator_resistance_Ohm,
            rotor_inductance_H, stator_inductance_H, mutual_inductance_H, pole_pairs)
    end
end

port_domains(::Resolver) = (Electrical, Electrical, MechanicalRotational, MechanicalRotational, Electrical, Electrical,
    Electrical, Electrical)
component_states(component::Resolver) = component.dynamic ? 4 : 1
component_internals(component::Resolver) = component.dynamic ? 0 : 2
initial_states(component::Resolver) = zeros(component_states(component))
# 동특성이 없으면 야코비안이 각도 상태를 따른다.
is_linear(component::Resolver) = component.dynamic

@inline function evaluate!(residual, jacobian, component::Resolver, view, point, mode)
    electrical_angle_rad = component.pole_pairs * state(point, view, 1)
    if component.dynamic
        # 전류는 상태다: p1, x1, y1로 들어가 p2, x2, y2로 나온다.
        primary_A = state(point, view, 2)
        x_current_A = state(point, view, 3)
        y_current_A = state(point, view, 4)
        add_flow!(residual, view, 1, primary_A)
        add_flow!(residual, view, 2, -primary_A)
        add_flow!(residual, view, 5, x_current_A)
        add_flow!(residual, view, 6, -x_current_A)
        add_flow!(residual, view, 7, y_current_A)
        add_flow!(residual, view, 8, -y_current_A)
        return nothing
    end
    x_ratio = component.transformation_ratio * cos(electrical_angle_rad)
    y_ratio = component.transformation_ratio * sin(electrical_angle_rad)
    x_current_A = internal(point, view, 1)
    y_current_A = internal(point, view, 2)
    x_index = view.internals[1]
    y_index = view.internals[2]
    # 1차 전류 i_p = −(K_x i_x + K_y i_y).
    primary_A = -(x_ratio * x_current_A + y_ratio * y_current_A)
    add_flow!(residual, view, 1, primary_A)
    add_flow!(residual, view, 2, -primary_A)
    positive_node = port_node(view, 1)
    negative_node = port_node(view, 2)
    add_jacobian!(jacobian, positive_node, x_index, -x_ratio)
    add_jacobian!(jacobian, positive_node, y_index, -y_ratio)
    add_jacobian!(jacobian, negative_node, x_index, x_ratio)
    add_jacobian!(jacobian, negative_node, y_index, y_ratio)
    add_flow!(residual, view, 5, x_current_A)
    add_flow!(residual, view, 6, -x_current_A)
    stamp_internal_flow!(jacobian, view, 5, 6, 1, 1.0)
    add_flow!(residual, view, 7, y_current_A)
    add_flow!(residual, view, 8, -y_current_A)
    stamp_internal_flow!(jacobian, view, 7, 8, 2, 1.0)
    # 2차 전압 v_x = K_x v_p, v_y = K_y v_p.
    primary_V = across(point, view, 1) - across(point, view, 2)
    add_equation!(residual, view, 1, across(point, view, 5) - across(point, view, 6) - x_ratio * primary_V)
    stamp_across_difference!(jacobian, view, 1, 5, 6)
    add_jacobian!(jacobian, x_index, port_node(view, 1), -x_ratio)
    add_jacobian!(jacobian, x_index, port_node(view, 2), x_ratio)
    add_equation!(residual, view, 2, across(point, view, 7) - across(point, view, 8) - y_ratio * primary_V)
    stamp_across_difference!(jacobian, view, 2, 7, 8)
    add_jacobian!(jacobian, y_index, port_node(view, 1), -y_ratio)
    add_jacobian!(jacobian, y_index, port_node(view, 2), y_ratio)
    return nothing
end

@inline function state_derivatives!(dx, component::Resolver, view, point, mode)
    dx[view.states[1]] = ee_relative_speed(point, view, 3, 4)
    if !component.dynamic
        return nothing
    end
    electrical_angle_rad = component.pole_pairs * state(point, view, 1)
    mutual_cos_H = component.mutual_inductance_H * cos(electrical_angle_rad)
    mutual_sin_H = component.mutual_inductance_H * sin(electrical_angle_rad)
    rotor_H = component.rotor_inductance_H
    stator_H = component.stator_inductance_H
    # 오른쪽 b = v − R i.
    primary_b = across(point, view, 1) - across(point, view, 2) - component.rotor_resistance_Ohm * state(point, view, 2)
    x_b = across(point, view, 5) - across(point, view, 6) - component.stator_resistance_Ohm * state(point, view, 3)
    y_b = across(point, view, 7) - across(point, view, 8) - component.stator_resistance_Ohm * state(point, view, 4)
    # 2·3행에서 di_x = (b_x − M cos di_p)/L_s, di_y = (b_y − M sin di_p)/L_s를 1행에 넣는다.
    effective_H = rotor_H - (mutual_cos_H^2 + mutual_sin_H^2) / stator_H
    primary_rate = (primary_b - (mutual_cos_H * x_b + mutual_sin_H * y_b) / stator_H) / effective_H
    dx[view.states[2]] = primary_rate
    dx[view.states[3]] = (x_b - mutual_cos_H * primary_rate) / stator_H
    dx[view.states[4]] = (y_b - mutual_sin_H * primary_rate) / stator_H
    return nothing
end

"""
    IncrementalShaftEncoder(; pulses_per_revolution=2, amplitude_V=5, index_offset_rad=0,
                            offset_is_initial_angle=true)

포트 (R, C, A, B, Z, Ref)이다. A, B, Z는 Ref에 대한 전압 원천이고 높으면 V_a, 낮으면 0 V다.
- A: sin(Nθ) > 0이면 높다. B: −cos(Nθ) > 0이면 높다 (θ가 늘 때 A가 B를 90° 앞선다).
- Z: φ에서 cos(φ − π/(2N)) > cos(π/(2N)), 곧 φ mod 2π ∈ (0, π/N)이면 높다 (펄스 길이가 A와 같다).

`offset_is_initial_angle=true` (기본, Simscape, docs/problems/173 17번)면 오프셋 θ_off는 축의 처음 각이다.
θ는 θ_off에서 시작하고 A, B, Z 모두 θ를 쓴다 (φ = θ). `false`면 예전 식이다: θ는 0에서 시작하고 Z만 φ = θ − θ_off를 쓴다.
모드는 비트 (A, B, Z) = (1, 2, 4)의 합이다. 비트마다 전환 요구 함수 (방향 +1)가 경계를 찾는다.
"""
struct IncrementalShaftEncoder <: Component
    pulses_per_revolution::Float64
    amplitude_V::Float64
    index_offset_rad::Float64
    offset_is_initial_angle::Bool

    function IncrementalShaftEncoder(; pulses_per_revolution=2, amplitude_V=5, index_offset_rad=0,
                                     offset_is_initial_angle=true)
        return new(positive_electrical_parameter(pulses_per_revolution, :pulses_per_revolution),
            positive_electrical_parameter(amplitude_V, :amplitude_V),
            finite_electrical_parameter(index_offset_rad, :index_offset_rad), Bool(offset_is_initial_angle))
    end
end

port_domains(::IncrementalShaftEncoder) = (MechanicalRotational, MechanicalRotational, Electrical, Electrical, Electrical,
    Electrical)
component_states(::IncrementalShaftEncoder) = 1
component_internals(::IncrementalShaftEncoder) = 3
component_guards(::IncrementalShaftEncoder) = 3
guard_directions(::IncrementalShaftEncoder) = (1, 1, 1)
encoder_initial_angle_rad(component::IncrementalShaftEncoder) =
    component.offset_is_initial_angle ? component.index_offset_rad : 0.0
initial_states(component::IncrementalShaftEncoder) = [encoder_initial_angle_rad(component)]

"""
    encoder_signals(component::IncrementalShaftEncoder, angle_rad)

각도 θ [rad]에서 감시 함수 (g_A, g_B, g_Z)를 돌려준다. 양수이면 그 출력이 높다.
"""
@inline function encoder_signals(component::IncrementalShaftEncoder, angle_rad)
    pulses = component.pulses_per_revolution
    index_angle_rad = component.offset_is_initial_angle ? angle_rad : angle_rad - component.index_offset_rad
    half_pulse_rad = pi / (2 * pulses)
    return (sin(pulses * angle_rad), -cos(pulses * angle_rad), cos(index_angle_rad - half_pulse_rad) - cos(half_pulse_rad))
end

# 출력 비트 k의 전환 요구: 비트가 꺼져 있으면 g_k, 켜져 있으면 −g_k다. 0을 위로 지나면 비트를 뒤집는다.
@inline function encoder_demand(signal, mode, bit)
    if (mode & bit) != 0
        return -signal
    end
    return signal
end

# 시작 각도에서 양수인 신호의 비트를 켠다.
function initial_mode(component::IncrementalShaftEncoder)
    signal_a, signal_b, signal_z = encoder_signals(component, encoder_initial_angle_rad(component))
    mode = 0
    if signal_a > 0
        mode += 1
    end
    if signal_b > 0
        mode += 2
    end
    if signal_z > 0
        mode += 4
    end
    return mode
end

next_mode(::IncrementalShaftEncoder, mode, guard) = xor(mode, 1 << (guard - 1))

@inline function guards!(values, component::IncrementalShaftEncoder, view, point, mode)
    signal_a, signal_b, signal_z = encoder_signals(component, state(point, view, 1))
    values[view.guards[1]] = encoder_demand(signal_a, mode, 1)
    values[view.guards[2]] = encoder_demand(signal_b, mode, 2)
    values[view.guards[3]] = encoder_demand(signal_z, mode, 4)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::IncrementalShaftEncoder, view, point, mode)
    high_V = component.amplitude_V
    a_V = (mode & 1) != 0 ? high_V : 0.0
    b_V = (mode & 2) != 0 ? high_V : 0.0
    z_V = (mode & 4) != 0 ? high_V : 0.0
    ee_stamp_voltage_source!(residual, jacobian, view, point, 3, 6, 1, a_V)
    ee_stamp_voltage_source!(residual, jacobian, view, point, 4, 6, 2, b_V)
    ee_stamp_voltage_source!(residual, jacobian, view, point, 5, 6, 3, z_V)
    return nothing
end

@inline function state_derivatives!(dx, ::IncrementalShaftEncoder, view, point, mode)
    dx[view.states[1]] = ee_relative_speed(point, view, 1, 2)
    return nothing
end

"""
    MagneticAngleSensor(; pole_pairs=1, x_amplitude_V=2.5, y_amplitude_V=2.5, x_offset_V=0, y_offset_V=0,
                        quadrature_error_rad=0, tumbling_V=0, output=:electrical)

Hall-Effect Rotary Encoder와 Inductive Rotor Position Sensor의 공통 식이다.
v_x = V_x0 + A_x cos(Nθ) + K sin θ,  v_y = V_y0 + A_y cos(Nθ − π/2 + β) + K sin θ.
`:electrical`이면 포트 (R, C, yp, yn, xp, xn)에서 v_y, v_x를 전압 원천으로 낸다.
`:angle`이면 포트 (R, C)이고 출력은 θ_out = atan2(v_y, v_x) [rad]다 (사분면을 구분한다고 가정).
`positive_angle=true`면 θ_out을 [0, 2π)로 옮긴다 (Inductive Rotor Position Sensor 기본, docs/problems/173 18번).
아니면 (−π, π]다.
"""
struct MagneticAngleSensor <: Component
    pole_pairs::Float64
    x_amplitude_V::Float64
    y_amplitude_V::Float64
    x_offset_V::Float64
    y_offset_V::Float64
    quadrature_error_rad::Float64
    tumbling_V::Float64
    electrical::Bool
    positive_angle::Bool

    function MagneticAngleSensor(; pole_pairs=1, x_amplitude_V=2.5, y_amplitude_V=2.5, x_offset_V=0, y_offset_V=0,
                                 quadrature_error_rad=0, tumbling_V=0, output=:electrical, positive_angle=false)
        if output ∉ (:electrical, :angle)
            throw(ArgumentError("output must be :electrical or :angle"))
        end
        return new(positive_electrical_parameter(pole_pairs, :pole_pairs),
            finite_electrical_parameter(x_amplitude_V, :x_amplitude_V),
            finite_electrical_parameter(y_amplitude_V, :y_amplitude_V),
            finite_electrical_parameter(x_offset_V, :x_offset_V), finite_electrical_parameter(y_offset_V, :y_offset_V),
            finite_electrical_parameter(quadrature_error_rad, :quadrature_error_rad),
            finite_electrical_parameter(tumbling_V, :tumbling_V), output === :electrical, Bool(positive_angle))
    end
end

"""
    HallEffectRotaryEncoder(; x_amplitude_V=2.5, y_amplitude_V=2.5, x_offset_V=0, y_offset_V=0,
                            quadrature_error_rad=0, output=:electrical)

Hall-Effect Rotary Encoder다 (`MagneticAngleSensor`, N = 1, K = 0).
"""
function HallEffectRotaryEncoder(; x_amplitude_V=2.5, y_amplitude_V=2.5, x_offset_V=0, y_offset_V=0,
                                 quadrature_error_rad=0, output=:electrical)
    return MagneticAngleSensor(; pole_pairs=1, x_amplitude_V, y_amplitude_V, x_offset_V, y_offset_V,
        quadrature_error_rad, output)
end

"""
    InductiveRotorPositionSensor(; pole_pairs=2, x_amplitude_V=2.5, y_amplitude_V=2.5, x_offset_V=0, y_offset_V=0,
                                 quadrature_error_rad=0, tumbling_V=0, output=:electrical, positive_angle=true)

Inductive Rotor Position Sensor다 (`MagneticAngleSensor`). 각도 출력은 기본으로 [0, 2π)다 (Simscape).
"""
function InductiveRotorPositionSensor(; pole_pairs=2, x_amplitude_V=2.5, y_amplitude_V=2.5, x_offset_V=0,
                                      y_offset_V=0, quadrature_error_rad=0, tumbling_V=0, output=:electrical,
                                      positive_angle=true)
    return MagneticAngleSensor(; pole_pairs, x_amplitude_V, y_amplitude_V, x_offset_V, y_offset_V,
        quadrature_error_rad, tumbling_V, output, positive_angle)
end

"""
    magnetic_sensor_voltages(component::MagneticAngleSensor, angle_rad)

각도 θ [rad]에서 (v_x, v_y) [V]를 돌려준다.
"""
@inline function magnetic_sensor_voltages(component::MagneticAngleSensor, angle_rad)
    electrical_angle_rad = component.pole_pairs * angle_rad
    tumbling_V = component.tumbling_V * sin(angle_rad)
    x_V = component.x_offset_V + component.x_amplitude_V * cos(electrical_angle_rad) + tumbling_V
    y_V = component.y_offset_V +
        component.y_amplitude_V * cos(electrical_angle_rad - pi / 2 + component.quadrature_error_rad) + tumbling_V
    return x_V, y_V
end

function port_domains(component::MagneticAngleSensor)
    if component.electrical
        return (MechanicalRotational, MechanicalRotational, Electrical, Electrical, Electrical, Electrical)
    end
    return (MechanicalRotational, MechanicalRotational)
end

component_states(::MagneticAngleSensor) = 1
component_internals(component::MagneticAngleSensor) = component.electrical ? 2 : 0
component_outputs(component::MagneticAngleSensor) = component.electrical ? 0 : 1
initial_states(::MagneticAngleSensor) = [0.0]

@inline function evaluate!(residual, jacobian, component::MagneticAngleSensor, view, point, mode)
    if component.electrical
        x_V, y_V = magnetic_sensor_voltages(component, state(point, view, 1))
        ee_stamp_voltage_source!(residual, jacobian, view, point, 3, 4, 1, y_V)
        ee_stamp_voltage_source!(residual, jacobian, view, point, 5, 6, 2, x_V)
    end
    return nothing
end

@inline function component_outputs!(y, component::MagneticAngleSensor, view, point, mode)
    if !component.electrical
        x_V, y_V = magnetic_sensor_voltages(component, state(point, view, 1))
        angle_rad = atan(y_V, x_V)
        y[view.outputs[1]] = component.positive_angle ? mod(angle_rad, 2pi) : angle_rad
    end
    return nothing
end

@inline function state_derivatives!(dx, ::MagneticAngleSensor, view, point, mode)
    dx[view.states[1]] = ee_relative_speed(point, view, 1, 2)
    return nothing
end
