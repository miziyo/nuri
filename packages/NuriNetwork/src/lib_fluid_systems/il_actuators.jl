# 작업 502 (lib_fluid_systems): Simscape Fluids 단동·복동 작동기 (IL), 단동·복동 회전 작동기 (IL).
# 문서에 따르면 작동기는 Foundation 기계 변환기 (IL)와 Hard Stop을 묶은 블록이다.
# 여기서는 블록을 변환기 (방마다 하나)와 Hard Stop으로 펼쳐 회로망에 더한다.

"""
    ActuatorIL

액체 방 N개 (단동 1, 복동 2)의 작동기 (IL)다. D는 `MechanicalTranslational` (직선) 또는
`MechanicalRotational` (회전)이다. `chambers`는 방마다의 `MechanicalConverterIL{D}`,
`hard_stop`은 행정 끝의 `TranslationalHardStop` 또는 `RotationalHardStop`이다.

변위 x = x_R − x_C, 방향 s (+1: A의 압력이 R을 C에 대해 + 방향으로 민다, −1: 반대).
- 방 A: V_A = V_dead,A + S_A s x (x = 0이면 방 A가 사체적이다).
- 방 B (복동): V_B = V_dead,B + S_B (L_s − s x), 변환기 방향 −s, 변환기 변위 x − s L_s.
- 행정 끝: s = +1이면 x ∈ [0, L_s], s = −1이면 x ∈ [−L_s, 0]. 벽 힘은 Hard Stop 식이다.
- R에서 C로 흐르는 힘 (토크)은 방마다 S s_k (p_env − p_k)의 합에 벽 힘을 더한 값이다.
"""
struct ActuatorIL{D, N, H}
    chambers::NTuple{N, MechanicalConverterIL{D}}
    hard_stop::H
end

# 방향 이름을 부호로 바꾼다.
function actuator_orientation_sign(orientation)
    if orientation === :positive
        return 1.0
    elseif orientation === :negative
        return -1.0
    end
    throw(ArgumentError("orientation must be :positive or :negative"))
end

# 행정 [0, L_s] (s = +1) 또는 [−L_s, 0] (s = −1)의 경계.
function actuator_bounds(sign, stroke)
    if sign > 0
        return 0.0, stroke
    end
    return -stroke, 0.0
end

function check_actuator_start(sign, stroke, initial_displacement)
    lower, upper = actuator_bounds(sign, stroke)
    if initial_displacement < lower || initial_displacement > upper
        throw(ArgumentError("initial displacement must lie within the stroke"))
    end
    return nothing
end

"""
    SingleActingActuatorIL(; piston_area_m2=0.01, stroke_m=0.1, dead_volume_m3=1e-5, orientation=:positive,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, hard_stop_model=:smooth,
        stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001,
        force_tolerance_N=0.001, initial_displacement_m=0, dynamic_compressibility=true, initial_pressure_Pa=101325,
        nominal_pressure_Pa=101325)

Simscape Single-Acting Actuator (IL)이다. 포트 순서 (A, R, C). `ActuatorIL`의 식을 쓴다.
"""
function SingleActingActuatorIL(; piston_area_m2=0.01, stroke_m=0.1, dead_volume_m3=1e-5,
        orientation=:positive, environment_spec=:atmospheric, environment_pressure_Pa=101325, hard_stop_model=:smooth,
        stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001,
        force_tolerance_N=0.001, initial_displacement_m=0, dynamic_compressibility=true, initial_pressure_Pa=101325,
        nominal_pressure_Pa=101325)
    sign = actuator_orientation_sign(orientation)
    stroke = positive_liquid_parameter(stroke_m, :stroke_m)
    check_actuator_start(sign, stroke, initial_displacement_m)
    chamber = TranslationalMechanicalConverterIL(; interface_area_m2=piston_area_m2, dead_volume_m3, orientation,
        initial_displacement_m, environment_spec, environment_pressure_Pa, dynamic_compressibility, initial_pressure_Pa,
        nominal_pressure_Pa)
    lower, upper = actuator_bounds(sign, stroke)
    stop = TranslationalHardStop(; upper_bound_m=upper, lower_bound_m=lower, model=hard_stop_model,
        upper_stiffness_N_m=stiffness_N_m, lower_stiffness_N_m=stiffness_N_m, upper_damping_N_s_m=damping_N_s_m,
        lower_damping_N_s_m=damping_N_s_m, transition_m, initial_position_m=initial_displacement_m, restitution,
        velocity_tolerance_m_s, force_tolerance_N)
    return ActuatorIL{MechanicalTranslational, 1, TranslationalHardStop}((chamber,), stop)
end

"""
    DoubleActingActuatorIL(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, stroke_m=0.1, dead_volume_A_m3=1e-5,
        dead_volume_B_m3=1e-5, orientation=:positive, environment_spec=:atmospheric, environment_pressure_Pa=101325,
        hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4, restitution=0.7,
        velocity_tolerance_m_s=0.001, force_tolerance_N=0.001, initial_displacement_m=0, dynamic_compressibility=true,
        initial_pressure_A_Pa=101325, initial_pressure_B_Pa=101325, nominal_pressure_A_Pa=101325,
        nominal_pressure_B_Pa=101325)

Simscape Double-Acting Actuator (IL)이다. 포트 순서 (A, B, R, C). 변위는 방 A 끝에서 잰다.
"""
function DoubleActingActuatorIL(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, stroke_m=0.1,
        dead_volume_A_m3=1e-5, dead_volume_B_m3=1e-5, orientation=:positive, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150,
        transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001, force_tolerance_N=0.001,
        initial_displacement_m=0, dynamic_compressibility=true, initial_pressure_A_Pa=101325,
        initial_pressure_B_Pa=101325, nominal_pressure_A_Pa=101325, nominal_pressure_B_Pa=101325)
    sign = actuator_orientation_sign(orientation)
    stroke = positive_liquid_parameter(stroke_m, :stroke_m)
    check_actuator_start(sign, stroke, initial_displacement_m)
    opposite = sign > 0 ? :negative : :positive
    chamber_a = TranslationalMechanicalConverterIL(; interface_area_m2=piston_area_A_m2, dead_volume_m3=dead_volume_A_m3,
        orientation, initial_displacement_m, environment_spec, environment_pressure_Pa, dynamic_compressibility,
        initial_pressure_Pa=initial_pressure_A_Pa, nominal_pressure_Pa=nominal_pressure_A_Pa)
    chamber_b = TranslationalMechanicalConverterIL(; interface_area_m2=piston_area_B_m2, dead_volume_m3=dead_volume_B_m3,
        orientation=opposite, initial_displacement_m=initial_displacement_m - sign * stroke, environment_spec,
        environment_pressure_Pa, dynamic_compressibility, initial_pressure_Pa=initial_pressure_B_Pa,
        nominal_pressure_Pa=nominal_pressure_B_Pa)
    lower, upper = actuator_bounds(sign, stroke)
    stop = TranslationalHardStop(; upper_bound_m=upper, lower_bound_m=lower, model=hard_stop_model,
        upper_stiffness_N_m=stiffness_N_m, lower_stiffness_N_m=stiffness_N_m, upper_damping_N_s_m=damping_N_s_m,
        lower_damping_N_s_m=damping_N_s_m, transition_m, initial_position_m=initial_displacement_m, restitution,
        velocity_tolerance_m_s, force_tolerance_N)
    return ActuatorIL{MechanicalTranslational, 2, TranslationalHardStop}((chamber_a, chamber_b), stop)
end

"""
    SingleActingRotaryActuatorIL(; volume_displacement_m3_rad=1e-4, stroke_rad=5, dead_volume_m3=1e-5,
        orientation=:positive, environment_spec=:atmospheric, environment_pressure_Pa=101325, hard_stop_model=:smooth,
        stiffness_N_m_rad=1e6, damping_N_m_s_rad=150, transition_rad=1e-3, restitution=0.7,
        velocity_tolerance_rad_s=0.1, torque_tolerance_N_m=0.001, initial_angle_rad=0, dynamic_compressibility=true,
        initial_pressure_Pa=101325, nominal_pressure_Pa=101325)

Simscape Single-Acting Rotary Actuator (IL)이다. 포트 순서 (A, R, C). 직선 작동기의 S를 체적 변위 D [m³/rad]로 바꾼다.
"""
function SingleActingRotaryActuatorIL(; volume_displacement_m3_rad=1e-4, stroke_rad=5, dead_volume_m3=1e-5,
        orientation=:positive, environment_spec=:atmospheric, environment_pressure_Pa=101325, hard_stop_model=:smooth,
        stiffness_N_m_rad=1e6, damping_N_m_s_rad=150, transition_rad=1e-3, restitution=0.7,
        velocity_tolerance_rad_s=0.1, torque_tolerance_N_m=0.001, initial_angle_rad=0, dynamic_compressibility=true,
        initial_pressure_Pa=101325, nominal_pressure_Pa=101325)
    sign = actuator_orientation_sign(orientation)
    stroke = positive_liquid_parameter(stroke_rad, :stroke_rad)
    check_actuator_start(sign, stroke, initial_angle_rad)
    chamber = RotationalMechanicalConverterIL(; volume_displacement_m3_rad, dead_volume_m3, orientation,
        initial_angle_rad, environment_spec, environment_pressure_Pa, dynamic_compressibility, initial_pressure_Pa,
        nominal_pressure_Pa)
    lower, upper = actuator_bounds(sign, stroke)
    stop = RotationalHardStop(; upper_bound_rad=upper, lower_bound_rad=lower, model=hard_stop_model,
        upper_stiffness_N_m_rad=stiffness_N_m_rad, lower_stiffness_N_m_rad=stiffness_N_m_rad,
        upper_damping_N_m_s_rad=damping_N_m_s_rad, lower_damping_N_m_s_rad=damping_N_m_s_rad, transition_rad,
        initial_angle_rad, restitution, velocity_tolerance_rad_s, torque_tolerance_N_m)
    return ActuatorIL{MechanicalRotational, 1, RotationalHardStop}((chamber,), stop)
end

"""
    DoubleActingRotaryActuatorIL(; volume_displacement_A_m3_rad=1e-4, volume_displacement_B_m3_rad=1e-4, stroke_rad=5,
        dead_volume_A_m3=1e-5, dead_volume_B_m3=1e-5, orientation=:positive, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m_rad=1e6, damping_N_m_s_rad=150,
        transition_rad=1e-3, restitution=0.7, velocity_tolerance_rad_s=0.1, torque_tolerance_N_m=0.001,
        initial_angle_rad=0, dynamic_compressibility=true, initial_pressure_A_Pa=101325, initial_pressure_B_Pa=101325,
        nominal_pressure_A_Pa=101325, nominal_pressure_B_Pa=101325)

Simscape Double-Acting Rotary Actuator (IL)이다. 포트 순서 (A, B, R, C). 각도는 방 A 끝에서 잰다.
"""
function DoubleActingRotaryActuatorIL(; volume_displacement_A_m3_rad=1e-4, volume_displacement_B_m3_rad=1e-4,
        stroke_rad=5, dead_volume_A_m3=1e-5, dead_volume_B_m3=1e-5, orientation=:positive, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m_rad=1e6, damping_N_m_s_rad=150,
        transition_rad=1e-3, restitution=0.7, velocity_tolerance_rad_s=0.1, torque_tolerance_N_m=0.001,
        initial_angle_rad=0, dynamic_compressibility=true, initial_pressure_A_Pa=101325, initial_pressure_B_Pa=101325,
        nominal_pressure_A_Pa=101325, nominal_pressure_B_Pa=101325)
    sign = actuator_orientation_sign(orientation)
    stroke = positive_liquid_parameter(stroke_rad, :stroke_rad)
    check_actuator_start(sign, stroke, initial_angle_rad)
    opposite = sign > 0 ? :negative : :positive
    chamber_a = RotationalMechanicalConverterIL(; volume_displacement_m3_rad=volume_displacement_A_m3_rad,
        dead_volume_m3=dead_volume_A_m3, orientation, initial_angle_rad, environment_spec, environment_pressure_Pa,
        dynamic_compressibility, initial_pressure_Pa=initial_pressure_A_Pa, nominal_pressure_Pa=nominal_pressure_A_Pa)
    chamber_b = RotationalMechanicalConverterIL(; volume_displacement_m3_rad=volume_displacement_B_m3_rad,
        dead_volume_m3=dead_volume_B_m3, orientation=opposite, initial_angle_rad=initial_angle_rad - sign * stroke,
        environment_spec, environment_pressure_Pa, dynamic_compressibility, initial_pressure_Pa=initial_pressure_B_Pa,
        nominal_pressure_Pa=nominal_pressure_B_Pa)
    lower, upper = actuator_bounds(sign, stroke)
    stop = RotationalHardStop(; upper_bound_rad=upper, lower_bound_rad=lower, model=hard_stop_model,
        upper_stiffness_N_m_rad=stiffness_N_m_rad, lower_stiffness_N_m_rad=stiffness_N_m_rad,
        upper_damping_N_m_s_rad=damping_N_m_s_rad, lower_damping_N_m_s_rad=damping_N_m_s_rad, transition_rad,
        initial_angle_rad, restitution, velocity_tolerance_rad_s, torque_tolerance_N_m)
    return ActuatorIL{MechanicalRotational, 2, RotationalHardStop}((chamber_a, chamber_b), stop)
end

"""
    add_component!(network::PhysicalNetwork, name, actuator::ActuatorIL, ports...)

작동기를 방 변환기 `name/A` (`name/B`)와 행정 끝 `name/stop`으로 펼쳐 더한다. ports는 단동 (a, r, c),
복동 (a, b, r, c)다. 더한 부품 번호의 벡터를 반환한다.
"""
function add_component!(network::PhysicalNetwork, name::AbstractString, actuator::ActuatorIL{D, N},
        ports::AbstractString...) where {D, N}
    if length(ports) != N + 2
        throw(ArgumentError("actuator with $N chamber(s) needs $(N + 2) port nodes"))
    end
    r = ports[N + 1]
    c = ports[N + 2]
    labels = ("A", "B")
    indices = Int[]
    for k in 1:N
        push!(indices, add_component!(network, "$name/$(labels[k])", actuator.chambers[k], ports[k], r, c))
    end
    push!(indices, add_component!(network, "$name/stop", actuator.hard_stop, r, c))
    return indices
end
