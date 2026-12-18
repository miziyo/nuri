# 신호형 센서 (PS Sensor, Gyro, Accelerometer, Proximity Sensor)를 조립한다.

const EE_STANDARD_GRAVITY_M_S2 = 9.80665

"""
    PSSensor(; output_type=:voltage, gain=1, offset=0, maximum_output=5, minimum_output=0.01)

포트 (+, −)이고 입력은 U다. Y = max(min(A U + B, Y_max), Y_min).
- `:voltage`: e₊ − e₋ = Y [V] (내부 미지수는 + 포트로 들어가는 전류).
- `:current`: Y [A]를 + 포트로 공급한다 (Controlled Current Source와 같은 방향).
- `:resistor`: e₊ − e₋ = Y i [Ω]. Y_min > 0이어야 한다.
"""
struct PSSensor <: Component
    output_type::Symbol
    gain::Float64
    offset::Float64
    maximum_output::Float64
    minimum_output::Float64

    function PSSensor(; output_type=:voltage, gain=1, offset=0, maximum_output=5, minimum_output=0.01)
        if output_type ∉ (:voltage, :current, :resistor)
            throw(ArgumentError("output_type must be :voltage, :current or :resistor"))
        end
        gain = finite_electrical_parameter(gain, :gain)
        offset = finite_electrical_parameter(offset, :offset)
        maximum_output = finite_electrical_parameter(maximum_output, :maximum_output)
        minimum_output = finite_electrical_parameter(minimum_output, :minimum_output)
        if minimum_output > maximum_output
            throw(ArgumentError("minimum_output must not exceed maximum_output"))
        end
        if output_type === :resistor && minimum_output <= 0
            throw(ArgumentError("minimum_output must be positive for :resistor"))
        end
        return new(output_type, gain, offset, maximum_output, minimum_output)
    end
end

port_domains(::PSSensor) = (Electrical, Electrical)
component_inputs(::PSSensor) = 1
component_internals(component::PSSensor) = component.output_type === :current ? 0 : 1
is_linear(component::PSSensor) = component.output_type !== :resistor

"""
    ps_sensor_output(component::PSSensor, u)

Y = max(min(A u + B, Y_max), Y_min)를 돌려준다.
"""
@inline function ps_sensor_output(component::PSSensor, u)
    return max(min(component.gain * u + component.offset, component.maximum_output), component.minimum_output)
end

@inline function evaluate!(residual, jacobian, component::PSSensor, view, point, mode)
    output = ps_sensor_output(component, input(point, view, 1))
    if component.output_type === :voltage
        return evaluate_across_source!(residual, jacobian, view, point, output)
    elseif component.output_type === :current
        return evaluate_through_source!(residual, view, -output)
    end
    return stamp_resistive_equation!(residual, jacobian, view, point, output)
end

"""
    RateVoltageSensor(; domain=MechanicalRotational, sensitivity_V=0.0125 * 180 / pi, zero_output_V=2.5,
                      maximum_output_V=4, minimum_output_V=1, dynamics=false, bandwidth_Hz=3000, initial_measurement=0,
                      measure_acceleration=false)

포트 (R, +, −)인 MEMS 센서 공통 식이다. 측정량 m에 대해 V = clamp(V₀ + S m, V_min, V_max)이고
e₊ − e₋ = V다 (내부 미지수는 + 포트로 들어가는 전류). τ = 1/(2π f_b)다.

- Gyro (`measure_acceleration = false`): m = ω_R. 동특성이 있으면 상태 m_f로 dm_f/dt = (ω_R − m_f)/τ.
- Accelerometer (`measure_acceleration = true`): m = dv_R/dt. 1차 지연만 지원한다: 상태 w로
  dw/dt = (v_R − w)/τ, m = (v_R − w)/τ (이것이 dm/dt = (a − m)/τ를 만족한다). 시작값 w = v_R(0) − τ m(0)이다.
"""
struct RateVoltageSensor{D} <: Component
    sensitivity_V::Float64
    zero_output_V::Float64
    maximum_output_V::Float64
    minimum_output_V::Float64
    dynamics::Bool
    time_constant_s::Float64
    initial_state::Float64
    measure_acceleration::Bool
end

function RateVoltageSensor(; domain=MechanicalRotational, sensitivity_V=0.0125 * 180 / pi, zero_output_V=2.5,
                           maximum_output_V=4, minimum_output_V=1, dynamics=false, bandwidth_Hz=3000,
                           initial_measurement=0, initial_velocity_m_s=0, measure_acceleration=false)
    sensitivity_V = finite_electrical_parameter(sensitivity_V, :sensitivity_V)
    zero_output_V = finite_electrical_parameter(zero_output_V, :zero_output_V)
    maximum_output_V = finite_electrical_parameter(maximum_output_V, :maximum_output_V)
    minimum_output_V = finite_electrical_parameter(minimum_output_V, :minimum_output_V)
    if minimum_output_V > maximum_output_V
        throw(ArgumentError("minimum_output_V must not exceed maximum_output_V"))
    end
    time_constant_s = 1 / (2pi * positive_electrical_parameter(bandwidth_Hz, :bandwidth_Hz))
    initial_measurement = finite_electrical_parameter(initial_measurement, :initial_measurement)
    if measure_acceleration
        if !dynamics
            throw(ArgumentError("the accelerometer needs dynamics = true (the network has no velocity derivative)"))
        end
        initial_state = finite_electrical_parameter(initial_velocity_m_s, :initial_velocity_m_s) -
            time_constant_s * initial_measurement
    else
        initial_state = initial_measurement
    end
    return RateVoltageSensor{domain}(sensitivity_V, zero_output_V, maximum_output_V, minimum_output_V, Bool(dynamics),
        time_constant_s, initial_state, Bool(measure_acceleration))
end

"""
    Gyro(; sensitivity_mV_s_deg=12.5, zero_output_V=2.5, maximum_output_V=4, minimum_output_V=1, dynamics=false,
         bandwidth_Hz=3000, initial_rate_rad_s=0)

Gyro다. 포트 (R 회전, +, −)이고 S = 12.5 mV/(deg/s)를 V/(rad/s)로 바꿔 쓴다.
"""
function Gyro(; sensitivity_mV_s_deg=12.5, zero_output_V=2.5, maximum_output_V=4, minimum_output_V=1, dynamics=false,
              bandwidth_Hz=3000, initial_rate_rad_s=0)
    sensitivity_V = sensitivity_mV_s_deg / 1000 * 180 / pi
    return RateVoltageSensor(; domain=MechanicalRotational, sensitivity_V, zero_output_V, maximum_output_V,
        minimum_output_V, dynamics, bandwidth_Hz, initial_measurement=initial_rate_rad_s)
end

"""
    Accelerometer(; sensitivity_mV_gee=1000, zero_output_V=2.5, maximum_output_V=4, minimum_output_V=1,
                  bandwidth_Hz=3000, initial_acceleration_m_s2=0, initial_velocity_m_s=0)

Accelerometer (전압 출력, 대역폭 있음)다. 포트 (R 병진, +, −)이고 S = 1000 mV/g를 V/(m/s²)로 바꿔 쓴다.
"""
function Accelerometer(; sensitivity_mV_gee=1000, zero_output_V=2.5, maximum_output_V=4, minimum_output_V=1,
                       bandwidth_Hz=3000, initial_acceleration_m_s2=0, initial_velocity_m_s=0)
    sensitivity_V = sensitivity_mV_gee / 1000 / EE_STANDARD_GRAVITY_M_S2
    return RateVoltageSensor(; domain=MechanicalTranslational, sensitivity_V, zero_output_V, maximum_output_V,
        minimum_output_V, dynamics=true, bandwidth_Hz, initial_measurement=initial_acceleration_m_s2,
        initial_velocity_m_s, measure_acceleration=true)
end

port_domains(::RateVoltageSensor{D}) where {D} = (D, Electrical, Electrical)
component_internals(::RateVoltageSensor) = 1
component_states(component::RateVoltageSensor) = component.dynamics ? 1 : 0
initial_states(component::RateVoltageSensor) = component.dynamics ? [component.initial_state] : Float64[]
is_linear(::RateVoltageSensor) = false

@inline function sensor_measurement(component::RateVoltageSensor, view, point)
    speed = across(point, view, 1)
    if component.measure_acceleration
        return (speed - state(point, view, 1)) / component.time_constant_s
    elseif component.dynamics
        return state(point, view, 1)
    end
    return speed
end

"""
    rate_sensor_voltage_V(component::RateVoltageSensor, measurement)

V = clamp(V₀ + S m, V_min, V_max) [V]와 ∂V/∂m을 돌려준다.
"""
@inline function rate_sensor_voltage_V(component::RateVoltageSensor, measurement)
    voltage_V = component.zero_output_V + component.sensitivity_V * measurement
    if voltage_V >= component.maximum_output_V
        return component.maximum_output_V, 0.0
    elseif voltage_V <= component.minimum_output_V
        return component.minimum_output_V, 0.0
    end
    return voltage_V, component.sensitivity_V
end

@inline function evaluate!(residual, jacobian, component::RateVoltageSensor, view, point, mode)
    voltage_V, slope = rate_sensor_voltage_V(component, sensor_measurement(component, view, point))
    current_A = internal(point, view, 1)
    current_index = view.internals[1]
    add_flow!(residual, view, 2, current_A)
    add_flow!(residual, view, 3, -current_A)
    stamp_internal_flow!(jacobian, view, 2, 3, 1, 1.0)
    add_equation!(residual, view, 1, across(point, view, 2) - across(point, view, 3) - voltage_V)
    stamp_across_difference!(jacobian, view, 1, 2, 3)
    # 측정량이 R 포트 속도를 바로 쓰면 (동특성 없는 Gyro, Accelerometer) 그 미분을 넣는다.
    if component.measure_acceleration
        add_jacobian!(jacobian, current_index, port_node(view, 1), -slope / component.time_constant_s)
    elseif !component.dynamics
        add_jacobian!(jacobian, current_index, port_node(view, 1), -slope)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::RateVoltageSensor, view, point, mode)
    if component.dynamics
        dx[view.states[1]] = (across(point, view, 1) - state(point, view, 1)) / component.time_constant_s
    end
    return nothing
end

"""
    ProximitySensor(; radial_offsets_m=[-25, -20, -15, -10, -5, 0, 5, 10, 15, 20, 25] .* 1e-3,
                    sensing_distances_m=[0, 0, 5, 8, 9.5, 10, 9.5, 8, 5, 0, 0] .* 1e-3, normally_open=true,
                    closed_resistance_Ohm=0.01, open_conductance_S=1e-8)

포트 (+, −)이고 입력은 (R 반지름 방향 거리, Z 수직 거리) [m]다. 감지 곡선 Z_c(R)는 표의 선형 보간이고
표 밖에서는 끝값을 쓴다. Z < Z_c(R)이면 감지한다. 접점은 N.O.이면 감지할 때 닫히고, N.C.이면 감지할 때 열린다.
닫힘은 i = v/R_closed, 열림은 i = G_open v다. 모드 1이 감지 상태이고 전환 요구 함수 (방향 +1)가 경계를 찾는다.
"""
struct ProximitySensor <: Component
    radial_offsets_m::Vector{Float64}
    sensing_distances_m::Vector{Float64}
    normally_open::Bool
    closed_resistance_Ohm::Float64
    open_conductance_S::Float64

    function ProximitySensor(; radial_offsets_m=[-25, -20, -15, -10, -5, 0, 5, 10, 15, 20, 25] .* 1e-3,
                             sensing_distances_m=[0, 0, 5, 8, 9.5, 10, 9.5, 8, 5, 0, 0] .* 1e-3, normally_open=true,
                             closed_resistance_Ohm=0.01, open_conductance_S=1e-8)
        radial_offsets_m = Float64[finite_electrical_parameter(r, :radial_offsets_m) for r in radial_offsets_m]
        sensing_distances_m = Float64[finite_electrical_parameter(z, :sensing_distances_m) for z in sensing_distances_m]
        if length(radial_offsets_m) < 2 || length(radial_offsets_m) != length(sensing_distances_m)
            throw(ArgumentError("radial_offsets_m and sensing_distances_m must have the same length of at least 2"))
        end
        if any(diff(radial_offsets_m) .<= 0)
            throw(ArgumentError("radial_offsets_m must be strictly increasing"))
        end
        closed_resistance_Ohm = positive_electrical_parameter(closed_resistance_Ohm, :closed_resistance_Ohm)
        open_conductance_S = ee_nonnegative_parameter(open_conductance_S, :open_conductance_S)
        return new(radial_offsets_m, sensing_distances_m, Bool(normally_open), closed_resistance_Ohm,
            open_conductance_S)
    end
end

"""
    sensing_distance_m(component::ProximitySensor, radial_m)

반지름 방향 거리 R [m]에서의 감지 거리 Z_c [m] (선형 보간, 표 밖은 끝값)다.
"""
function sensing_distance_m(component::ProximitySensor, radial_m)
    offsets = component.radial_offsets_m
    distances = component.sensing_distances_m
    if radial_m <= first(offsets)
        return first(distances)
    elseif radial_m >= last(offsets)
        return last(distances)
    end
    upper = searchsortedfirst(offsets, radial_m)
    lower = upper - 1
    fraction = (radial_m - offsets[lower]) / (offsets[upper] - offsets[lower])
    return distances[lower] + fraction * (distances[upper] - distances[lower])
end

port_domains(::ProximitySensor) = (Electrical, Electrical)
component_inputs(::ProximitySensor) = 2
component_guards(::ProximitySensor) = 1
guard_directions(::ProximitySensor) = (1,)
next_mode(::ProximitySensor, mode, guard) = 1 - mode

@inline function guards!(values, component::ProximitySensor, view, point, mode)
    margin_m = sensing_distance_m(component, input(point, view, 1)) - input(point, view, 2)
    # 감지하지 않을 때는 Z_c − Z가 양수가 되면, 감지할 때는 그것이 0 아래로 가면 바꾼다.
    values[view.guards[1]] = mode == 1 ? -margin_m : margin_m
    return nothing
end

@inline function evaluate!(residual, jacobian, component::ProximitySensor, view, point, mode)
    detected = mode == 1
    closed = detected == component.normally_open
    if closed
        return evaluate_dissipator!(residual, jacobian, view, point, 1 / component.closed_resistance_Ohm)
    end
    return evaluate_dissipator!(residual, jacobian, view, point, component.open_conductance_S)
end
