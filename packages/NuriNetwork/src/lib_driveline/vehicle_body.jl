# Driveline Vehicle Body: 두 축 차량의 세로 운동과 앞·뒤 바퀴 수직 하중을 계산한다.

"""
    VehicleBody(; mass_kg=1200, front_distance_m=1.4, rear_distance_m=1.6, cg_height_m=0.5, wheels_per_axle=2,
                frontal_area_m2=3, drag_coefficient=0.4, air_density_kg_m3=1.18, gravity_m_s2=9.81,
                initial_velocity_m_s=0, pitch=false, pitch_inertia_kg_m2=4000, front_stiffness_N_m=1e4,
                front_damping_N_s_m=1e4, rear_stiffness_N_m=1e4, rear_damping_N_s_m=1e4)

Simscape Driveline Vehicle Body. 포트는 H (차체의 세로 병진)다. 입력은 (u₁ 바람 속도 V_w [m/s], u₂ 경사각 β [rad])이다.
상태는 차체 속도 V [m/s]이고 H의 속도와 같다. 내부 미지수 q [N]는 H에서 차체로 들어가는 힘 (타이어 견인력의 합)이다.

    m dV/dt = q − F_d − m g sin β
    F_d = ½ C_d ρ A (V + V_w) |V + V_w|

앞축 중심까지 a, 뒤축 중심까지 b, 무게중심 높이 h로 축마다 바퀴 하나의 수직 하중 [N]은

    N_F = (b m g cos β − h (F_d + m g sin β + m dV/dt)) / ((a + b) n)
    N_R = (a m g cos β + h (F_d + m g sin β + m dV/dt)) / ((a + b) n)

이다 (n은 축당 바퀴 수). 출력은 (V, N_R, N_F)이다 (`.ssc` 포트 순서).

`pitch=true`이면 (`.ssc`의 피치 모델, 하드 스톱 없음) 상태에 피치각 θ와 피치 각속도 θ'을 더하고
현가 힘 F_sF = −k_F a θ − c_F a θ', F_sR = k_R b θ + c_R b θ'를 축 하중에 더한다:

    J θ'' = h q + a F_sF − b F_sR
    N_F = ((b m g cos β − h q) / (a + b) + F_sF) / n,  N_R = ((a m g cos β + h q) / (a + b) + F_sR) / n
"""
struct VehicleBody <: Component
    mass_kg::Float64
    front_distance_m::Float64
    rear_distance_m::Float64
    cg_height_m::Float64
    wheels_per_axle::Int
    frontal_area_m2::Float64
    drag_coefficient::Float64
    air_density_kg_m3::Float64
    gravity_m_s2::Float64
    initial_velocity_m_s::Float64
    pitch::Bool
    pitch_inertia_kg_m2::Float64
    front_stiffness_N_m::Float64
    front_damping_N_s_m::Float64
    rear_stiffness_N_m::Float64
    rear_damping_N_s_m::Float64

    function VehicleBody(; mass_kg=1200, front_distance_m=1.4, rear_distance_m=1.6, cg_height_m=0.5,
                         wheels_per_axle=2, frontal_area_m2=3, drag_coefficient=0.4, air_density_kg_m3=1.18,
                         gravity_m_s2=9.81, initial_velocity_m_s=0, pitch=false, pitch_inertia_kg_m2=4000,
                         front_stiffness_N_m=1e4, front_damping_N_s_m=1e4, rear_stiffness_N_m=1e4,
                         rear_damping_N_s_m=1e4)
        mass_kg = checked_positive_parameter(mass_kg, :mass_kg)
        front_distance_m = checked_positive_parameter(front_distance_m, :front_distance_m)
        rear_distance_m = checked_positive_parameter(rear_distance_m, :rear_distance_m)
        cg_height_m = checked_nonnegative_parameter(cg_height_m, :cg_height_m)
        frontal_area_m2 = checked_nonnegative_parameter(frontal_area_m2, :frontal_area_m2)
        drag_coefficient = checked_nonnegative_parameter(drag_coefficient, :drag_coefficient)
        air_density_kg_m3 = checked_nonnegative_parameter(air_density_kg_m3, :air_density_kg_m3)
        gravity_m_s2 = checked_nonnegative_parameter(gravity_m_s2, :gravity_m_s2)
        if wheels_per_axle isa Integer
            if wheels_per_axle < 1
                throw(ArgumentError("wheels_per_axle must be a positive integer"))
            end
        else
            throw(ArgumentError("wheels_per_axle must be a positive integer"))
        end
        initial_velocity_m_s = finite_mechanical_parameter(initial_velocity_m_s, :initial_velocity_m_s)
        pitch_inertia_kg_m2 = checked_positive_parameter(pitch_inertia_kg_m2, :pitch_inertia_kg_m2)
        front_stiffness_N_m = checked_nonnegative_parameter(front_stiffness_N_m, :front_stiffness_N_m)
        front_damping_N_s_m = checked_nonnegative_parameter(front_damping_N_s_m, :front_damping_N_s_m)
        rear_stiffness_N_m = checked_nonnegative_parameter(rear_stiffness_N_m, :rear_stiffness_N_m)
        rear_damping_N_s_m = checked_nonnegative_parameter(rear_damping_N_s_m, :rear_damping_N_s_m)
        return new(mass_kg, front_distance_m, rear_distance_m, cg_height_m, wheels_per_axle, frontal_area_m2,
            drag_coefficient, air_density_kg_m3, gravity_m_s2, initial_velocity_m_s, pitch, pitch_inertia_kg_m2,
            front_stiffness_N_m, front_damping_N_s_m, rear_stiffness_N_m, rear_damping_N_s_m)
    end
end

port_domains(::VehicleBody) = (MechanicalTranslational,)
component_states(body::VehicleBody) = body.pitch ? 3 : 1
momentum_states(::VehicleBody) = (1,)
component_internals(::VehicleBody) = 1
component_inputs(::VehicleBody) = 2
component_outputs(::VehicleBody) = 3
function initial_states(body::VehicleBody)
    if body.pitch
        return [body.initial_velocity_m_s, 0.0, 0.0]
    end
    return [body.initial_velocity_m_s]
end

# 앞·뒤 현가 힘 (F_sF, F_sR) [N]. 피치가 없으면 0이다.
@inline function suspension_forces(body::VehicleBody, view, point)
    if body.pitch
        angle_rad = state(point, view, 2)
        rate_rad_s = state(point, view, 3)
        front_m = body.front_distance_m
        rear_m = body.rear_distance_m
        front_N = -body.front_stiffness_N_m * front_m * angle_rad - body.front_damping_N_s_m * front_m * rate_rad_s
        rear_N = body.rear_stiffness_N_m * rear_m * angle_rad + body.rear_damping_N_s_m * rear_m * rate_rad_s
        return front_N, rear_N
    end
    return 0.0, 0.0
end

"""
    vehicle_drag_force(body, velocity_m_s, wind_m_s)

공기 저항 F_d = ½ C_d ρ A (V + V_w) |V + V_w| [N]를 반환한다.
"""
@inline function vehicle_drag_force(body::VehicleBody, velocity_m_s, wind_m_s)
    air_speed_m_s = velocity_m_s + wind_m_s
    return 0.5 * body.drag_coefficient * body.air_density_kg_m3 * body.frontal_area_m2 * air_speed_m_s *
        abs(air_speed_m_s)
end

# 차체에 걸리는 저항 F_d + m g sin β [N]와 경사각.
@inline function vehicle_resistance(body::VehicleBody, view, point)
    velocity_m_s = state(point, view, 1)
    incline_rad = input(point, view, 2)
    drag_N = vehicle_drag_force(body, velocity_m_s, input(point, view, 1))
    grade_N = body.mass_kg * body.gravity_m_s2 * sin(incline_rad)
    return drag_N + grade_N, incline_rad
end

@inline function evaluate!(residual, jacobian, ::VehicleBody, view, point, mode)
    # H의 속도는 상태 V와 같다 (관성과 같은 저장형 식).
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, body::VehicleBody, view, point, mode)
    resistance_N, _ = vehicle_resistance(body, view, point)
    traction_N = internal(point, view, 1)
    dx[view.states[1]] = (traction_N - resistance_N) / body.mass_kg
    if body.pitch
        front_N, rear_N = suspension_forces(body, view, point)
        moment_N_m = body.cg_height_m * traction_N + body.front_distance_m * front_N - body.rear_distance_m * rear_N
        dx[view.states[2]] = state(point, view, 3)
        dx[view.states[3]] = moment_N_m / body.pitch_inertia_kg_m2
    end
    return nothing
end

@inline function component_outputs!(y, body::VehicleBody, view, point, mode)
    incline_rad = input(point, view, 2)
    # m dV/dt + F_d + m g sin β = q (견인력의 합).
    traction_N = internal(point, view, 1)
    wheelbase_m = body.front_distance_m + body.rear_distance_m
    weight_N = body.mass_kg * body.gravity_m_s2 * cos(incline_rad)
    pitch_transfer_N = body.cg_height_m * traction_N
    wheels = body.wheels_per_axle
    front_N, rear_N = suspension_forces(body, view, point)
    y[view.outputs[1]] = state(point, view, 1)
    y[view.outputs[2]] = ((body.front_distance_m * weight_N + pitch_transfer_N) / wheelbase_m + rear_N) / wheels
    y[view.outputs[3]] = ((body.rear_distance_m * weight_N - pitch_transfer_N) / wheelbase_m + front_N) / wheels
    return nothing
end
