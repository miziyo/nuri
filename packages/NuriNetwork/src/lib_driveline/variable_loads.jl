# Driveline 하중·차량 블록: Variable Inertia, Variable Mass, Unbalanced Load, Rolling Resistance,
# Road Profile, Longitudinal Vehicle. 식과 기본값은 `.ssc` (PC 원본, 저장소에 올리지 않음)를 따른다.

# 운동량 저장형 한 포트 식: 포트로 들어오는 흐름 q는 내부 미지수이고 e₁ − e₂ = p / m이다.
@inline function evaluate_momentum_store!(residual, jacobian, view, point, momentum, capacity)
    evaluate_through_source!(residual, view, internal(point, view, 1))
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    add_equation!(residual, view, 1, across_difference(point, view) - momentum / capacity)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    return nothing
end

"""
    VariableStorage

가변 관성·질량 `VariableInertia`, `VariableMass`의 공통 부품이다 (D는 회전 또는 병진 분야).
상태는 운동량 p, 입력 u₁은 관성 또는 질량 m이고 dp/dt = q, e = p / max(m, m_min)이다.
"""
struct VariableStorage{D<:Domain} <: Component
    minimum_capacity::Float64
    initial_momentum::Float64
end

"""
    VariableInertia(; minimum_inertia_kg_m2=0.1, initial_momentum_N_m_s=0)

Simscape Driveline Variable Inertia. 포트 A 하나, 입력 u₁은 관성 I [kg·m²]다. 상태는 각운동량 L이고

    dL/dt = τ,  ω = L / max(I, I_min)

이다 (τ는 A에서 들어오는 토크). I가 바뀌어도 L은 이어진다.
"""
function VariableInertia(; minimum_inertia_kg_m2=0.1, initial_momentum_N_m_s=0)
    minimum = checked_positive_parameter(minimum_inertia_kg_m2, :minimum_inertia_kg_m2)
    momentum = finite_mechanical_parameter(initial_momentum_N_m_s, :initial_momentum_N_m_s)
    return VariableStorage{MechanicalRotational}(minimum, momentum)
end

"""
    VariableMass(; minimum_mass_kg=0.1, initial_momentum_N_s=0)

Simscape Driveline Variable Mass. 포트 A 하나, 입력 u₁은 질량 M [kg]다. 상태는 운동량 p이고
dp/dt = f, v = p / max(M, M_min)이다.
"""
function VariableMass(; minimum_mass_kg=0.1, initial_momentum_N_s=0)
    minimum = checked_positive_parameter(minimum_mass_kg, :minimum_mass_kg)
    momentum = finite_mechanical_parameter(initial_momentum_N_s, :initial_momentum_N_s)
    return VariableStorage{MechanicalTranslational}(minimum, momentum)
end

port_domains(::VariableStorage{D}) where {D} = (D,)
component_states(::VariableStorage) = 1
momentum_states(::VariableStorage) = (1,)
component_internals(::VariableStorage) = 1
component_inputs(::VariableStorage) = 1
# e = p / m의 상태 계수 1 / m이 입력에 따라 바뀐다.
has_state_dependent_coefficients(::VariableStorage) = true
initial_states(component::VariableStorage) = [component.initial_momentum]

@inline function evaluate!(residual, jacobian, component::VariableStorage, view, point, mode)
    capacity = max(input(point, view, 1), component.minimum_capacity)
    return evaluate_momentum_store!(residual, jacobian, view, point, state(point, view, 1), capacity)
end

@inline function state_derivatives!(dx, ::VariableStorage, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1)
    return nothing
end

"""
    UnbalancedLoad(; parameterization=:circular, inertia_kg_m2=1, mass_kg=1, axis_offset_m=0.01,
                   rotation_radius_m=0.01, inline_radius_m=0.01, perpendicular_radius_m=0.005,
                   initial_angle_rad=0, initial_momentum_N_m_s=0)

Simscape Driveline Unbalanced Load. 포트 I 하나. 상태는 각 θ와 각운동량 L이고

    J(θ) = J₀ + m [(r_in cos θ + r_axis)² + (r_perp sin θ)²],  ω = L / J(θ),  dL/dt = τ,  dθ/dt = ω

이다. `:circular`는 r_in = r_perp = r_rotation, `:elliptical`은 주어진 r_in, r_perp를 쓴다.
표 매개변수화는 아직 없다.
"""
struct UnbalancedLoad <: Component
    inertia_kg_m2::Float64
    mass_kg::Float64
    axis_offset_m::Float64
    inline_radius_m::Float64
    perpendicular_radius_m::Float64
    initial_angle_rad::Float64
    initial_momentum_N_m_s::Float64

    function UnbalancedLoad(; parameterization=:circular, inertia_kg_m2=1, mass_kg=1, axis_offset_m=0.01,
                            rotation_radius_m=0.01, inline_radius_m=0.01, perpendicular_radius_m=0.005,
                            initial_angle_rad=0, initial_momentum_N_m_s=0)
        inertia_kg_m2 = checked_positive_parameter(inertia_kg_m2, :inertia_kg_m2)
        mass_kg = checked_nonnegative_parameter(mass_kg, :mass_kg)
        axis_offset_m = finite_mechanical_parameter(axis_offset_m, :axis_offset_m)
        if parameterization === :circular
            inline_radius_m = checked_nonnegative_parameter(rotation_radius_m, :rotation_radius_m)
            perpendicular_radius_m = inline_radius_m
        elseif parameterization === :elliptical
            inline_radius_m = checked_nonnegative_parameter(inline_radius_m, :inline_radius_m)
            perpendicular_radius_m = checked_nonnegative_parameter(perpendicular_radius_m, :perpendicular_radius_m)
        else
            throw(ArgumentError("parameterization must be :circular or :elliptical"))
        end
        initial_angle_rad = finite_mechanical_parameter(initial_angle_rad, :initial_angle_rad)
        initial_momentum_N_m_s = finite_mechanical_parameter(initial_momentum_N_m_s, :initial_momentum_N_m_s)
        return new(inertia_kg_m2, mass_kg, axis_offset_m, inline_radius_m, perpendicular_radius_m,
            initial_angle_rad, initial_momentum_N_m_s)
    end
end

port_domains(::UnbalancedLoad) = (MechanicalRotational,)
component_states(::UnbalancedLoad) = 2
momentum_states(::UnbalancedLoad) = (2,)
component_internals(::UnbalancedLoad) = 1
has_state_dependent_coefficients(::UnbalancedLoad) = true
initial_states(load::UnbalancedLoad) = [load.initial_angle_rad, load.initial_momentum_N_m_s]

"""
    unbalanced_inertia(load, angle_rad)

각 θ에서의 관성 J(θ) [kg·m²]를 반환한다.
"""
@inline function unbalanced_inertia(load::UnbalancedLoad, angle_rad)
    inline_m = load.inline_radius_m * cos(angle_rad) + load.axis_offset_m
    perpendicular_m = load.perpendicular_radius_m * sin(angle_rad)
    return load.inertia_kg_m2 + load.mass_kg * (inline_m^2 + perpendicular_m^2)
end

@inline function evaluate!(residual, jacobian, load::UnbalancedLoad, view, point, mode)
    inertia = unbalanced_inertia(load, state(point, view, 1))
    return evaluate_momentum_store!(residual, jacobian, view, point, state(point, view, 2), inertia)
end

@inline function state_derivatives!(dx, load::UnbalancedLoad, view, point, mode)
    dx[view.states[1]] = state(point, view, 2) / unbalanced_inertia(load, state(point, view, 1))
    dx[view.states[2]] = internal(point, view, 1)
    return nothing
end

"""
    RollingResistance(; model=:constant, coefficient=0.015, velocity_threshold_m_s=1e-3,
                      minimum_normal_force_N=1e-4, pressure_Pa=250e3, pressure_exponent=-0.003,
                      load_exponent=0.97, velocity_coefficients=[84e-4, 6.2e-4, 1.6e-4])

Simscape Driveline Rolling Resistance. 포트 H 하나, 입력 u₁은 수직력 N [N]이다. 포트로 들어오는 힘은

    `:constant`:           F = c_rr N tanh(4 v / v_th)
    `:pressure_velocity`:  F = p^α N^β (a + b |v| + c v²) tanh(4 v / v_th)

이고 N < N_min이면 F = 0이다 (p [Pa], N [N]은 단위 없는 수로 쓴다). ISO 28580 매개변수화는 아직 없다.
"""
struct RollingResistance <: Component
    model::Symbol
    coefficient::Float64
    velocity_threshold_m_s::Float64
    minimum_normal_force_N::Float64
    pressure_Pa::Float64
    pressure_exponent::Float64
    load_exponent::Float64
    velocity_coefficients::NTuple{3, Float64}

    function RollingResistance(; model=:constant, coefficient=0.015, velocity_threshold_m_s=1e-3,
                               minimum_normal_force_N=1e-4, pressure_Pa=250e3, pressure_exponent=-0.003,
                               load_exponent=0.97, velocity_coefficients=[84e-4, 6.2e-4, 1.6e-4])
        if model !== :constant && model !== :pressure_velocity
            throw(ArgumentError("model must be :constant or :pressure_velocity"))
        end
        coefficient = checked_nonnegative_parameter(coefficient, :coefficient)
        velocity_threshold_m_s = checked_positive_parameter(velocity_threshold_m_s, :velocity_threshold_m_s)
        minimum_normal_force_N = checked_nonnegative_parameter(minimum_normal_force_N, :minimum_normal_force_N)
        pressure_Pa = checked_positive_parameter(pressure_Pa, :pressure_Pa)
        pressure_exponent = finite_mechanical_parameter(pressure_exponent, :pressure_exponent)
        load_exponent = finite_mechanical_parameter(load_exponent, :load_exponent)
        if length(velocity_coefficients) != 3
            throw(ArgumentError("velocity_coefficients must have three values"))
        end
        velocity_coefficients = Tuple(Float64(value) for value in velocity_coefficients)
        return new(model, coefficient, velocity_threshold_m_s, minimum_normal_force_N, pressure_Pa,
            pressure_exponent, load_exponent, velocity_coefficients)
    end
end

port_domains(::RollingResistance) = (MechanicalTranslational,)
component_inputs(::RollingResistance) = 1
is_linear(::RollingResistance) = false

"""
    rolling_resistance_force(component, normal_force_N, velocity_m_s)

구름 저항 F [N]와 ∂F/∂v를 반환한다.
"""
@inline function rolling_resistance_force(component::RollingResistance, normal_force_N, velocity_m_s)
    if normal_force_N < component.minimum_normal_force_N
        return 0.0, 0.0
    end
    threshold = component.velocity_threshold_m_s
    smooth_sign = tanh(4 * velocity_m_s / threshold)
    smooth_slope = 4 / threshold * (1 - smooth_sign^2)
    if component.model === :constant
        scale = component.coefficient * normal_force_N
        return scale * smooth_sign, scale * smooth_slope
    end
    a, b, c = component.velocity_coefficients
    load_scale = component.pressure_Pa^component.pressure_exponent * normal_force_N^component.load_exponent
    speed_term = a + b * abs(velocity_m_s) + c * velocity_m_s^2
    speed_slope = b * sign(velocity_m_s) + 2 * c * velocity_m_s
    force = load_scale * speed_term * smooth_sign
    slope = load_scale * (speed_slope * smooth_sign + speed_term * smooth_slope)
    return force, slope
end

@inline function evaluate!(residual, jacobian, component::RollingResistance, view, point, mode)
    velocity_m_s = across(point, view, 1) - across(point, view, 2)
    force, slope = rolling_resistance_force(component, input(point, view, 1), velocity_m_s)
    add_flow!(residual, view, 1, force)
    add_flow!(residual, view, 2, -force)
    stamp_conductance!(jacobian, view, 1, 2, slope)
    return nothing
end

"""
    RoadProfile(; front_distance_m=1.4, rear_distance_m=1.6, positions_m=[-10, 0, 10],
                heights_m=[0, 0, 0.25], initial_position_m=0)

Simscape Driveline Road Profile. 포트 H 하나 (속도만 읽고 힘은 없다), 출력 y₁은 경사각 β [rad]다.
상태는 차량 위치 x (dx/dt = v_H)이고 높이 표 h(x)는 smooth 보간, 표 밖은 끝 값이다.

    β = asin((h(x + a) − h(x − b)) / (a + b))
"""
struct RoadProfile <: Component
    front_distance_m::Float64
    rear_distance_m::Float64
    height_curve::SmoothCurve
    initial_position_m::Float64

    function RoadProfile(; front_distance_m=1.4, rear_distance_m=1.6, positions_m=[-10.0, 0.0, 10.0],
                         heights_m=[0.0, 0.0, 0.25], initial_position_m=0)
        front_distance_m = checked_positive_parameter(front_distance_m, :front_distance_m)
        rear_distance_m = checked_positive_parameter(rear_distance_m, :rear_distance_m)
        height_curve = SmoothCurve(positions_m, heights_m; extrapolation=:nearest)
        initial_position_m = finite_mechanical_parameter(initial_position_m, :initial_position_m)
        return new(front_distance_m, rear_distance_m, height_curve, initial_position_m)
    end
end

port_domains(::RoadProfile) = (MechanicalTranslational,)
component_states(::RoadProfile) = 1
component_outputs(::RoadProfile) = 1
initial_states(road::RoadProfile) = [road.initial_position_m]

"""
    road_incline(road, position_m)

위치 x에서 경사각 β [rad]를 반환한다.
"""
@inline function road_incline(road::RoadProfile, position_m)
    front_m = curve_value(road.height_curve, position_m + road.front_distance_m)
    rear_m = curve_value(road.height_curve, position_m - road.rear_distance_m)
    return asin((front_m - rear_m) / (road.front_distance_m + road.rear_distance_m))
end

@inline evaluate!(residual, jacobian, ::RoadProfile, view, point, mode) = nothing

@inline function state_derivatives!(dx, ::RoadProfile, view, point, mode)
    dx[view.states[1]] = across(point, view, 1) - across(point, view, 2)
    return nothing
end

@inline function component_outputs!(y, road::RoadProfile, view, point, mode)
    y[view.outputs[1]] = road_incline(road, state(point, view, 1))
    return nothing
end

"""
    LongitudinalVehicle(; mass_kg=1200, wheel_radius_m=0.3, rolling_coefficient=0.0136, drag_coefficient=0.31,
                        frontal_area_m2=2.3, air_density_kg_m3=1.184, gravity_m_s2=9.81,
                        velocity_threshold_m_s=0.3, speed_threshold_rad_s=0.01, initial_speed_rad_s=0,
                        resistance_model=:coefficients, resistance_N=120, resistance_slope_N_s_m=1.8,
                        resistance_square_N_s2_m2=0.389, slope_input=:grade_percent, acceleration_output=false)

Simscape Driveline Longitudinal Vehicle. 포트 Axle 하나, 입력은 (제동력 F_b [N], 경사, 바람 V_w [m/s]),
출력은 차속 V [m/s]이고 `acceleration_output`을 켜면 둘째 출력이 가속도 a/g [1]다. 상태는 축 각속도 ω, V = R ω이고

    M dV/dt = τ / R − max(0, F_b) tanh(ω / ω₁)
              − [(A + B max(0, V)) cos θ + C (V + V_w) |V + V_w|] tanh(V / V₁) − M g sin θ

이다. A = C_r M g, B = 0, C = ½ C_d A_f ρ이고, `resistance_model=:measured`이면 잰 값 A = `resistance_N`,
B = `resistance_slope_N_s_m`, C = `resistance_square_N_s2_m2`를 쓴다. 경사 입력은 `slope_input`이 정한다:
`:grade_percent`는 θ = atan(경사 / 100), `:grade`는 θ = atan(경사), `:angle`은 θ = 경사 [rad]다.
"""
struct LongitudinalVehicle <: Component
    mass_kg::Float64
    wheel_radius_m::Float64
    constant_resistance_N::Float64
    linear_resistance_N_s_m::Float64
    quadratic_resistance_N_s2_m2::Float64
    gravity_m_s2::Float64
    velocity_threshold_m_s::Float64
    speed_threshold_rad_s::Float64
    initial_speed_rad_s::Float64
    slope_input::Symbol
    acceleration_output::Bool

    function LongitudinalVehicle(; mass_kg=1200, wheel_radius_m=0.3, rolling_coefficient=0.0136,
                                 drag_coefficient=0.31, frontal_area_m2=2.3, air_density_kg_m3=1.184,
                                 gravity_m_s2=9.81, velocity_threshold_m_s=0.3, speed_threshold_rad_s=0.01,
                                 initial_speed_rad_s=0, resistance_model=:coefficients, resistance_N=120,
                                 resistance_slope_N_s_m=1.8, resistance_square_N_s2_m2=0.389,
                                 slope_input=:grade_percent, acceleration_output=false)
        mass_kg = checked_positive_parameter(mass_kg, :mass_kg)
        wheel_radius_m = checked_positive_parameter(wheel_radius_m, :wheel_radius_m)
        rolling_coefficient = checked_nonnegative_parameter(rolling_coefficient, :rolling_coefficient)
        drag_coefficient = checked_nonnegative_parameter(drag_coefficient, :drag_coefficient)
        frontal_area_m2 = checked_nonnegative_parameter(frontal_area_m2, :frontal_area_m2)
        air_density_kg_m3 = checked_nonnegative_parameter(air_density_kg_m3, :air_density_kg_m3)
        gravity_m_s2 = checked_nonnegative_parameter(gravity_m_s2, :gravity_m_s2)
        velocity_threshold_m_s = checked_positive_parameter(velocity_threshold_m_s, :velocity_threshold_m_s)
        speed_threshold_rad_s = checked_positive_parameter(speed_threshold_rad_s, :speed_threshold_rad_s)
        initial_speed_rad_s = finite_mechanical_parameter(initial_speed_rad_s, :initial_speed_rad_s)
        if resistance_model == :measured
            resistance = checked_nonnegative_parameter.((resistance_N, resistance_slope_N_s_m, resistance_square_N_s2_m2),
                (:resistance_N, :resistance_slope_N_s_m, :resistance_square_N_s2_m2))
        elseif resistance_model == :coefficients
            resistance = (rolling_coefficient * mass_kg * gravity_m_s2, 0.0,
                0.5 * drag_coefficient * frontal_area_m2 * air_density_kg_m3)
        else
            throw(ArgumentError("resistance_model must be :coefficients or :measured"))
        end
        if slope_input ∉ (:grade_percent, :grade, :angle)
            throw(ArgumentError("slope_input must be :grade_percent, :grade or :angle"))
        end
        if acceleration_output && gravity_m_s2 == 0
            throw(ArgumentError("acceleration_output needs a positive gravity_m_s2"))
        end
        return new(mass_kg, wheel_radius_m, resistance..., gravity_m_s2, velocity_threshold_m_s, speed_threshold_rad_s,
            initial_speed_rad_s, slope_input, acceleration_output)
    end
end

port_domains(::LongitudinalVehicle) = (MechanicalRotational,)
component_states(::LongitudinalVehicle) = 1
momentum_states(::LongitudinalVehicle) = (1,)
component_internals(::LongitudinalVehicle) = 1
component_inputs(::LongitudinalVehicle) = 3
component_outputs(vehicle::LongitudinalVehicle) = vehicle.acceleration_output ? 2 : 1
initial_states(vehicle::LongitudinalVehicle) = [vehicle.initial_speed_rad_s]

"""
    longitudinal_resistance(vehicle, speed_rad_s, brake_N, slope, wind_m_s)

축 토크를 뺀 저항력 합 [N] (제동, 구름·공기, 경사)을 반환한다.
"""
@inline function longitudinal_resistance(vehicle::LongitudinalVehicle, speed_rad_s, brake_N, slope,
                                         wind_m_s)
    velocity_m_s = vehicle.wheel_radius_m * speed_rad_s
    incline_rad = vehicle.slope_input === :grade_percent ? atan(slope / 100) :
        vehicle.slope_input === :grade ? atan(slope) : slope
    brake_force_N = max(0.0, brake_N) * tanh(speed_rad_s / vehicle.speed_threshold_rad_s)
    air_speed_m_s = velocity_m_s + wind_m_s
    road_N = (vehicle.constant_resistance_N + vehicle.linear_resistance_N_s_m * max(0.0, velocity_m_s)) *
        cos(incline_rad) + vehicle.quadratic_resistance_N_s2_m2 * air_speed_m_s * abs(air_speed_m_s)
    road_N *= tanh(velocity_m_s / vehicle.velocity_threshold_m_s)
    return brake_force_N + road_N + vehicle.mass_kg * vehicle.gravity_m_s2 * sin(incline_rad)
end

@inline function evaluate!(residual, jacobian, ::LongitudinalVehicle, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

# 가속도 a = (τ/R − 저항)/M [m/s²].
@inline function vehicle_acceleration(vehicle::LongitudinalVehicle, view, point)
    resistance_N = longitudinal_resistance(vehicle, state(point, view, 1), input(point, view, 1),
        input(point, view, 2), input(point, view, 3))
    return (internal(point, view, 1) / vehicle.wheel_radius_m - resistance_N) / vehicle.mass_kg
end

@inline function state_derivatives!(dx, vehicle::LongitudinalVehicle, view, point, mode)
    dx[view.states[1]] = vehicle_acceleration(vehicle, view, point) / vehicle.wheel_radius_m
    return nothing
end

@inline function component_outputs!(y, vehicle::LongitudinalVehicle, view, point, mode)
    y[view.outputs[1]] = vehicle.wheel_radius_m * state(point, view, 1)
    if vehicle.acceleration_output
        y[view.outputs[2]] = vehicle_acceleration(vehicle, view, point) / vehicle.gravity_m_s2
    end
    return nothing
end
