# Driveline Three-Axle Vehicle Body: 세 축 차량의 세로 운동, 상하·피치 운동과 축별 바퀴 수직 하중.

"""
    ThreeAxleVehicleBody(; mass_kg=5000, wheels_per_axle=(2, 4, 4), cg_distance_m=3, middle_distance_m=4,
                         rear_distance_m=5, cg_height_m=1.5, pitch_inertia_kg_m2=15000, frontal_area_m2=8,
                         drag_coefficient=0.6, air_density_kg_m3=1.18, gravity_m_s2=9.81,
                         stiffness_N_m=1e5, damping_N_s_m=1e4, initial_velocity_m_s=0, initial_incline_rad=0,
                         initial_traction_N=0)

Simscape Driveline Three-Axle Vehicle Body (선형 현가, 하드 스톱 없음). 포트 H, 입력 (바람 V_w [m/s],
경사각 β [rad]), 출력 (V, N_F, N_M, N_R)이다. 길이는 앞축에서 잰다: 무게중심 L_cg, 가운데 축 L_m, 뒤축 L_r.
상태는 (V, z, ż, θ, θ')이고 축 변위 z_F = z + L_cg θ, z_M = z − (L_m − L_cg) θ, z_R = z − (L_r − L_cg) θ,
축 현가 힘 F_i = −k z_i − c ż_i (위로 미는 힘, 축마다 같은 k, c)로

    m dV/dt = q − ½ C_d ρ A (V + V_w) |V + V_w| − m g sin β
    m z'' = F_F + F_M + F_R − m g cos β
    J θ'' = (h + z) q + L_cg F_F − (L_m − L_cg) F_M − (L_r − L_cg) F_R

이다 (q는 H에서 들어오는 견인력, 팔은 지금의 무게중심 높이 h + z). 처음 (z, θ)는 경사 β₀ = `initial_incline_rad`,
견인력 q₀ = `initial_traction_N`의 상하·피치 평형이다. Simscape는 처음 입력으로 이 평형을 스스로 푼다
(PC 기록 2026-12-24, docs/problems/174). Nuri 부품은 처음 입력을 모르므로 두 값을 매개변수로 받는다. 바퀴 하나의 하중은 N_i = F_i / n_i다.
`.ssc`의 m V dβ/dt 항 (경사 변화율)은 아직 없다.
"""
struct ThreeAxleVehicleBody <: Component
    mass_kg::Float64
    wheels_per_axle::NTuple{3, Int}
    arms_m::NTuple{3, Float64}
    cg_height_m::Float64
    pitch_inertia_kg_m2::Float64
    drag_factor::Float64
    gravity_m_s2::Float64
    stiffness_N_m::Float64
    damping_N_s_m::Float64
    initial_state::Vector{Float64}

    function ThreeAxleVehicleBody(; mass_kg=5000, wheels_per_axle=(2, 4, 4), cg_distance_m=3, middle_distance_m=4,
                                  rear_distance_m=5, cg_height_m=1.5, pitch_inertia_kg_m2=15000, frontal_area_m2=8,
                                  drag_coefficient=0.6, air_density_kg_m3=1.18, gravity_m_s2=9.81,
                                  stiffness_N_m=1e5, damping_N_s_m=1e4, initial_velocity_m_s=0,
                                  initial_incline_rad=0, initial_traction_N=0)
        mass_kg = checked_positive_parameter(mass_kg, :mass_kg)
        if length(wheels_per_axle) != 3 || any(count -> !(count isa Integer) || count < 1, wheels_per_axle)
            throw(ArgumentError("wheels_per_axle must be three positive integers"))
        end
        cg_distance_m = checked_positive_parameter(cg_distance_m, :cg_distance_m)
        middle_distance_m = checked_positive_parameter(middle_distance_m, :middle_distance_m)
        rear_distance_m = checked_positive_parameter(rear_distance_m, :rear_distance_m)
        if middle_distance_m <= cg_distance_m || rear_distance_m <= middle_distance_m
            throw(ArgumentError("distances must satisfy cg < middle < rear"))
        end
        cg_height_m = checked_nonnegative_parameter(cg_height_m, :cg_height_m)
        pitch_inertia_kg_m2 = checked_positive_parameter(pitch_inertia_kg_m2, :pitch_inertia_kg_m2)
        frontal_area_m2 = checked_nonnegative_parameter(frontal_area_m2, :frontal_area_m2)
        drag_coefficient = checked_nonnegative_parameter(drag_coefficient, :drag_coefficient)
        air_density_kg_m3 = checked_nonnegative_parameter(air_density_kg_m3, :air_density_kg_m3)
        gravity_m_s2 = checked_nonnegative_parameter(gravity_m_s2, :gravity_m_s2)
        stiffness_N_m = checked_positive_parameter(stiffness_N_m, :stiffness_N_m)
        damping_N_s_m = checked_nonnegative_parameter(damping_N_s_m, :damping_N_s_m)
        initial_velocity_m_s = finite_mechanical_parameter(initial_velocity_m_s, :initial_velocity_m_s)
        # 축의 앞쪽 팔 길이 (앞축 +, 가운데·뒤 −).
        arms_m = (cg_distance_m, cg_distance_m - middle_distance_m, cg_distance_m - rear_distance_m)
        incline_rad = finite_mechanical_parameter(initial_incline_rad, :initial_incline_rad)
        traction_N = finite_mechanical_parameter(initial_traction_N, :initial_traction_N)
        heave_m, pitch_rad = three_axle_equilibrium(arms_m, stiffness_N_m, mass_kg * gravity_m_s2 * cos(incline_rad),
            cg_height_m, traction_N)
        drag_factor = 0.5 * drag_coefficient * frontal_area_m2 * air_density_kg_m3
        return new(mass_kg, Tuple(Int(count) for count in wheels_per_axle), arms_m, cg_height_m,
            pitch_inertia_kg_m2, drag_factor, gravity_m_s2, stiffness_N_m, damping_N_s_m,
            [initial_velocity_m_s, heave_m, 0.0, pitch_rad, 0.0])
    end
end

# 정적 평형: Σ k (z + aᵢ θ) = −W cos β, Σ k aᵢ (z + aᵢ θ) − q z = h q.
function three_axle_equilibrium(arms_m, stiffness_N_m, weight_N, cg_height_m=0.0, traction_N=0.0)
    first_moment = sum(arms_m)
    second_moment = sum(arm^2 for arm in arms_m)
    matrix = [3stiffness_N_m stiffness_N_m*first_moment;
              stiffness_N_m*first_moment-traction_N stiffness_N_m*second_moment]
    solution = matrix \ [-weight_N, cg_height_m * traction_N]
    return solution[1], solution[2]
end

port_domains(::ThreeAxleVehicleBody) = (MechanicalTranslational,)
component_states(::ThreeAxleVehicleBody) = 5
momentum_states(::ThreeAxleVehicleBody) = (1,)
component_internals(::ThreeAxleVehicleBody) = 1
component_inputs(::ThreeAxleVehicleBody) = 2
component_outputs(::ThreeAxleVehicleBody) = 4
initial_states(body::ThreeAxleVehicleBody) = copy(body.initial_state)

"""
    three_axle_forces(body, heave_m, heave_rate_m_s, pitch_rad, pitch_rate_rad_s)

앞, 가운데, 뒤 축 현가 힘 (F_F, F_M, F_R) [N]을 반환한다.
"""
@inline function three_axle_forces(body::ThreeAxleVehicleBody, heave_m, heave_rate_m_s, pitch_rad, pitch_rate_rad_s)
    return ntuple(3) do i
        arm = body.arms_m[i]
        -body.stiffness_N_m * (heave_m + arm * pitch_rad) - body.damping_N_s_m * (heave_rate_m_s + arm * pitch_rate_rad_s)
    end
end

@inline function three_axle_forces(body::ThreeAxleVehicleBody, view, point)
    return three_axle_forces(body, state(point, view, 2), state(point, view, 3), state(point, view, 4),
        state(point, view, 5))
end

@inline function evaluate!(residual, jacobian, ::ThreeAxleVehicleBody, view, point, mode)
    return evaluate_across_store!(residual, jacobian, view, point, 0.0)
end

@inline function state_derivatives!(dx, body::ThreeAxleVehicleBody, view, point, mode)
    velocity_m_s = state(point, view, 1)
    incline_rad = input(point, view, 2)
    air_speed_m_s = velocity_m_s + input(point, view, 1)
    traction_N = internal(point, view, 1)
    weight_N = body.mass_kg * body.gravity_m_s2
    resistance_N = body.drag_factor * air_speed_m_s * abs(air_speed_m_s) + weight_N * sin(incline_rad)
    forces = three_axle_forces(body, view, point)
    moment_N_m = (body.cg_height_m + state(point, view, 2)) * traction_N + sum(body.arms_m[i] * forces[i] for i in 1:3)
    dx[view.states[1]] = (traction_N - resistance_N) / body.mass_kg
    dx[view.states[2]] = state(point, view, 3)
    dx[view.states[3]] = (sum(forces) - weight_N * cos(incline_rad)) / body.mass_kg
    dx[view.states[4]] = state(point, view, 5)
    dx[view.states[5]] = moment_N_m / body.pitch_inertia_kg_m2
    return nothing
end

@inline function component_outputs!(y, body::ThreeAxleVehicleBody, view, point, mode)
    forces = three_axle_forces(body, view, point)
    y[view.outputs[1]] = state(point, view, 1)
    for i in 1:3
        y[view.outputs[i + 1]] = forces[i] / body.wheels_per_axle[i]
    end
    return nothing
end
