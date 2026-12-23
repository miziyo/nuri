# 작업 502, 502b (lib_fluid_systems): Simscape Fluids 작동기. IL 단동·복동 (직선, 회전), TL·G·MA 단동·복동.
# 문서에 따르면 작동기는 Foundation 기계 변환기 (IL, TL, G, MA)와 Hard Stop, 운동 센서를 묶은 블록이다.
# 여기서는 블록을 변환기 (방마다 하나)와 Hard Stop으로 펼쳐 회로망에 더한다.

"""
    FluidActuator

유체 방 N개 (단동 1, 복동 2)의 작동기다. D는 `MechanicalTranslational` (직선) 또는
`MechanicalRotational` (회전)이다. `chambers`는 방마다의 기계 변환기 (IL, TL, G, MA),
`hard_stop`은 행정 끝의 `TranslationalHardStop` 또는 `RotationalHardStop`이다.

변위 x = x_R − x_C, 방향 s (+1: A의 압력이 R을 C에 대해 + 방향으로 민다, −1: 반대).
- 방 A: V_A = V_dead,A + S_A s x (x = 0이면 방 A가 사체적이다).
- 방 B (복동): V_B = V_dead,B + S_B (L_s − s x), 변환기 방향 −s, 변환기 변위 x − s L_s.
- 행정 끝: s = +1이면 x ∈ [0, L_s], s = −1이면 x ∈ [−L_s, 0]. 벽 힘은 Hard Stop 식이다.
- R에서 C로 흐르는 힘 (토크)은 방마다 S s_k (p_env − p_k)의 합에 벽 힘을 더한 값이다.
"""
struct FluidActuator{D, N, C <: Tuple, H}
    chambers::C
    hard_stop::H
end

# 변환기가 열 포트 H를 갖는지 (IL은 없다).
actuator_heat_port(::MechanicalConverterIL) = false
actuator_heat_port(::Any) = true

# 방 변환기 N개와 행정 끝을 묶는다. make_chamber(k, orientation, displacement)는 방 k의 변환기를 만든다.
# 방 A는 방향 s와 변위 x₀, 방 B는 방향 −s와 변위 x₀ − s L_s다.
function fluid_actuator(make_chamber, chamber_count, stroke, orientation, initial_displacement, make_stop)
    sign = actuator_orientation_sign(orientation)
    stroke = positive_liquid_parameter(stroke, :stroke)
    check_actuator_start(sign, stroke, initial_displacement)
    opposite = sign > 0 ? :negative : :positive
    chamber_a = make_chamber(1, orientation, initial_displacement)
    if chamber_count == 1
        chambers = (chamber_a,)
    else
        chambers = (chamber_a, make_chamber(2, opposite, initial_displacement - sign * stroke))
    end
    lower, upper = actuator_bounds(sign, stroke)
    stop = make_stop(lower, upper)
    return FluidActuator{domain_of(chamber_a), chamber_count, typeof(chambers), typeof(stop)}(chambers, stop)
end

domain_of(::MechanicalConverterIL{D}) where {D} = D
domain_of(::MechanicalConverterTL{D}) where {D} = D
domain_of(::MechanicalConverterG{D}) where {D} = D
domain_of(::MechanicalConverterMA{D}) where {D} = D

function translational_actuator_stop(lower, upper, hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m,
        initial_displacement_m, restitution, velocity_tolerance_m_s, force_tolerance_N)
    return TranslationalHardStop(; upper_bound_m=upper, lower_bound_m=lower, model=hard_stop_model,
        upper_stiffness_N_m=stiffness_N_m, lower_stiffness_N_m=stiffness_N_m, upper_damping_N_s_m=damping_N_s_m,
        lower_damping_N_s_m=damping_N_s_m, transition_m, initial_position_m=initial_displacement_m, restitution,
        velocity_tolerance_m_s, force_tolerance_N)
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

Simscape Single-Acting Actuator (IL)이다. 포트 순서 (A, R, C). `FluidActuator`의 식을 쓴다.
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
    return FluidActuator{MechanicalTranslational, 1, typeof((chamber,)), TranslationalHardStop}((chamber,), stop)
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
    return FluidActuator{MechanicalTranslational, 2, typeof((chamber_a, chamber_b)), TranslationalHardStop}((chamber_a, chamber_b), stop)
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
    return FluidActuator{MechanicalRotational, 1, typeof((chamber,)), RotationalHardStop}((chamber,), stop)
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
    return FluidActuator{MechanicalRotational, 2, typeof((chamber_a, chamber_b)), RotationalHardStop}((chamber_a, chamber_b), stop)
end

# ---------------------------------------------------------------------------
# 작업 502b: TL, G, MA 단동·복동 (직선)
# ---------------------------------------------------------------------------

# 행정 끝 키워드 (직선)를 Hard Stop 생성 함수로 묶는다.
function linear_stop_maker(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m, initial_displacement_m,
        restitution, velocity_tolerance_m_s, force_tolerance_N)
    return (lower, upper) -> translational_actuator_stop(lower, upper, hard_stop_model, stiffness_N_m, damping_N_s_m,
        transition_m, initial_displacement_m, restitution, velocity_tolerance_m_s, force_tolerance_N)
end

"""
    SingleActingActuatorTL(; piston_area_m2=0.01, stroke_m=0.1, dead_volume_m3=1e-5, orientation=:positive,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m=1e10,
        damping_N_s_m=150, transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001, force_tolerance_N=0.001,
        initial_displacement_m=0, initial_pressure_Pa=101325, initial_temperature_K=293.15)

Simscape Single-Acting Actuator (TL)이다. 포트 순서 (A, R, C, H). 방은 `TranslationalMechanicalConverterTL`
(포트 A의 면적 = 피스톤 면적)이다. 압축성 없는 방식은 아직 없다.
"""
function SingleActingActuatorTL(; piston_area_m2=0.01, stroke_m=0.1, dead_volume_m3=1e-5, orientation=:positive,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m=1e10,
        damping_N_s_m=150, transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001, force_tolerance_N=0.001,
        initial_displacement_m=0, initial_pressure_Pa=101325, initial_temperature_K=293.15)
    make_chamber(k, chamber_orientation, displacement) = TranslationalMechanicalConverterTL(;
        interface_area_m2=piston_area_m2, dead_volume_m3, orientation=chamber_orientation,
        initial_displacement_m=displacement, environment_spec, environment_pressure_Pa, initial_pressure_Pa,
        initial_temperature_K)
    make_stop = linear_stop_maker(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m, initial_displacement_m,
        restitution, velocity_tolerance_m_s, force_tolerance_N)
    return fluid_actuator(make_chamber, 1, stroke_m, orientation, initial_displacement_m, make_stop)
end

"""
    DoubleActingActuatorTL(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, stroke_m=0.1, dead_volume_A_m3=1e-5,
        dead_volume_B_m3=1e-5, orientation=:positive, environment_spec=:atmospheric, environment_pressure_Pa=101325,
        hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4, restitution=0.7,
        velocity_tolerance_m_s=0.001, force_tolerance_N=0.001, initial_displacement_m=0, initial_pressure_A_Pa=101325,
        initial_pressure_B_Pa=101325, initial_temperature_A_K=293.15, initial_temperature_B_K=293.15)

Simscape Double-Acting Actuator (TL)이다. 포트 순서 (A, B, R, C, HA, HB). 방마다 열 포트가 따로 있다.
"""
function DoubleActingActuatorTL(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, stroke_m=0.1, dead_volume_A_m3=1e-5,
        dead_volume_B_m3=1e-5, orientation=:positive, environment_spec=:atmospheric, environment_pressure_Pa=101325,
        hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4, restitution=0.7,
        velocity_tolerance_m_s=0.001, force_tolerance_N=0.001, initial_displacement_m=0, initial_pressure_A_Pa=101325,
        initial_pressure_B_Pa=101325, initial_temperature_A_K=293.15, initial_temperature_B_K=293.15)
    areas = (piston_area_A_m2, piston_area_B_m2)
    dead_volumes = (dead_volume_A_m3, dead_volume_B_m3)
    pressures = (initial_pressure_A_Pa, initial_pressure_B_Pa)
    temperatures = (initial_temperature_A_K, initial_temperature_B_K)
    make_chamber(k, chamber_orientation, displacement) = TranslationalMechanicalConverterTL(;
        interface_area_m2=areas[k], dead_volume_m3=dead_volumes[k], orientation=chamber_orientation,
        initial_displacement_m=displacement, environment_spec, environment_pressure_Pa, initial_pressure_Pa=pressures[k],
        initial_temperature_K=temperatures[k])
    make_stop = linear_stop_maker(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m, initial_displacement_m,
        restitution, velocity_tolerance_m_s, force_tolerance_N)
    return fluid_actuator(make_chamber, 2, stroke_m, orientation, initial_displacement_m, make_stop)
end

"""
    SingleActingActuatorG(; piston_area_m2=0.01, area_A_m2=0.01, stroke_m=0.1, dead_volume_m3=1e-5,
        orientation=:positive, environment_spec=:atmospheric, environment_pressure_Pa=101325, hard_stop_model=:smooth,
        stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001,
        force_tolerance_N=0.001, initial_displacement_m=0, initial_pressure_Pa=101325, initial_temperature_K=293.15)

Simscape Single-Acting Actuator (G)이다. 포트 순서 (A, R, C, H). 방은 `TranslationalMechanicalConverterG`다.
"""
function SingleActingActuatorG(; piston_area_m2=0.01, area_A_m2=0.01, stroke_m=0.1, dead_volume_m3=1e-5,
        orientation=:positive, environment_spec=:atmospheric, environment_pressure_Pa=101325, hard_stop_model=:smooth,
        stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001,
        force_tolerance_N=0.001, initial_displacement_m=0, initial_pressure_Pa=101325, initial_temperature_K=293.15)
    make_chamber(k, chamber_orientation, displacement) = TranslationalMechanicalConverterG(;
        interface_area_m2=piston_area_m2, dead_volume_m3, area_A_m2, orientation=chamber_orientation,
        initial_displacement_m=displacement, environment_spec, environment_pressure_Pa, initial_pressure_Pa,
        initial_temperature_K)
    make_stop = linear_stop_maker(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m, initial_displacement_m,
        restitution, velocity_tolerance_m_s, force_tolerance_N)
    return fluid_actuator(make_chamber, 1, stroke_m, orientation, initial_displacement_m, make_stop)
end

"""
    DoubleActingActuatorG(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, area_A_m2=0.01, area_B_m2=0.01, stroke_m=0.1,
        dead_volume_A_m3=1e-5, dead_volume_B_m3=1e-5, orientation=:positive, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150,
        transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001, force_tolerance_N=0.001,
        initial_displacement_m=0, initial_pressure_A_Pa=101325, initial_pressure_B_Pa=101325,
        initial_temperature_A_K=293.15, initial_temperature_B_K=293.15)

Simscape Double-Acting Actuator (G)이다. 포트 순서 (A, B, R, C, HA, HB).
"""
function DoubleActingActuatorG(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, area_A_m2=0.01, area_B_m2=0.01,
        stroke_m=0.1, dead_volume_A_m3=1e-5, dead_volume_B_m3=1e-5, orientation=:positive, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150,
        transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001, force_tolerance_N=0.001,
        initial_displacement_m=0, initial_pressure_A_Pa=101325, initial_pressure_B_Pa=101325,
        initial_temperature_A_K=293.15, initial_temperature_B_K=293.15)
    areas = (piston_area_A_m2, piston_area_B_m2)
    port_areas = (area_A_m2, area_B_m2)
    dead_volumes = (dead_volume_A_m3, dead_volume_B_m3)
    pressures = (initial_pressure_A_Pa, initial_pressure_B_Pa)
    temperatures = (initial_temperature_A_K, initial_temperature_B_K)
    make_chamber(k, chamber_orientation, displacement) = TranslationalMechanicalConverterG(;
        interface_area_m2=areas[k], dead_volume_m3=dead_volumes[k], area_A_m2=port_areas[k],
        orientation=chamber_orientation, initial_displacement_m=displacement, environment_spec, environment_pressure_Pa,
        initial_pressure_Pa=pressures[k], initial_temperature_K=temperatures[k])
    make_stop = linear_stop_maker(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m, initial_displacement_m,
        restitution, velocity_tolerance_m_s, force_tolerance_N)
    return fluid_actuator(make_chamber, 2, stroke_m, orientation, initial_displacement_m, make_stop)
end

"""
    SingleActingActuatorMA(; piston_area_m2=0.01, area_A_m2=0.01, stroke_m=0.1, dead_volume_m3=1e-5,
        orientation=:positive, environment_spec=:atmospheric, environment_pressure_Pa=101325, hard_stop_model=:smooth,
        stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001,
        force_tolerance_N=0.001, initial_displacement_m=0, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        moist_air=(;))

Simscape Single-Acting Actuator (MA)이다. 포트 순서 (A, R, C, H). 방은 `TranslationalMechanicalConverterMA`이고
moist_air의 키워드 (습도, 응축, 습기 원천)를 그대로 넘긴다.
"""
function SingleActingActuatorMA(; piston_area_m2=0.01, area_A_m2=0.01, stroke_m=0.1, dead_volume_m3=1e-5,
        orientation=:positive, environment_spec=:atmospheric, environment_pressure_Pa=101325, hard_stop_model=:smooth,
        stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001,
        force_tolerance_N=0.001, initial_displacement_m=0, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        moist_air=(;))
    make_chamber(k, chamber_orientation, displacement) = TranslationalMechanicalConverterMA(;
        interface_area_m2=piston_area_m2, dead_volume_m3, area_A_m2, orientation=chamber_orientation,
        initial_displacement_m=displacement, environment_spec, environment_pressure_Pa, initial_pressure_Pa,
        initial_temperature_K, moist_air...)
    make_stop = linear_stop_maker(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m, initial_displacement_m,
        restitution, velocity_tolerance_m_s, force_tolerance_N)
    return fluid_actuator(make_chamber, 1, stroke_m, orientation, initial_displacement_m, make_stop)
end

"""
    DoubleActingActuatorMA(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, area_A_m2=0.01, area_B_m2=0.01, stroke_m=0.1,
        dead_volume_A_m3=1e-5, dead_volume_B_m3=1e-5, orientation=:positive, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150,
        transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001, force_tolerance_N=0.001,
        initial_displacement_m=0, initial_pressure_A_Pa=101325, initial_pressure_B_Pa=101325,
        initial_temperature_A_K=293.15, initial_temperature_B_K=293.15, moist_air_A=(;), moist_air_B=(;))

Simscape Double-Acting Actuator (MA)이다. 포트 순서 (A, B, R, C, HA, HB).
"""
function DoubleActingActuatorMA(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, area_A_m2=0.01, area_B_m2=0.01,
        stroke_m=0.1, dead_volume_A_m3=1e-5, dead_volume_B_m3=1e-5, orientation=:positive, environment_spec=:atmospheric,
        environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150,
        transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001, force_tolerance_N=0.001,
        initial_displacement_m=0, initial_pressure_A_Pa=101325, initial_pressure_B_Pa=101325,
        initial_temperature_A_K=293.15, initial_temperature_B_K=293.15, moist_air_A=(;), moist_air_B=(;))
    areas = (piston_area_A_m2, piston_area_B_m2)
    port_areas = (area_A_m2, area_B_m2)
    dead_volumes = (dead_volume_A_m3, dead_volume_B_m3)
    pressures = (initial_pressure_A_Pa, initial_pressure_B_Pa)
    temperatures = (initial_temperature_A_K, initial_temperature_B_K)
    moist_air = (moist_air_A, moist_air_B)
    make_chamber(k, chamber_orientation, displacement) = TranslationalMechanicalConverterMA(;
        interface_area_m2=areas[k], dead_volume_m3=dead_volumes[k], area_A_m2=port_areas[k],
        orientation=chamber_orientation, initial_displacement_m=displacement, environment_spec, environment_pressure_Pa,
        initial_pressure_Pa=pressures[k], initial_temperature_K=temperatures[k], moist_air[k]...)
    make_stop = linear_stop_maker(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m, initial_displacement_m,
        restitution, velocity_tolerance_m_s, force_tolerance_N)
    return fluid_actuator(make_chamber, 2, stroke_m, orientation, initial_displacement_m, make_stop)
end

"""
    DoubleActingActuatorGIL(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, area_B_m2=1e-3, stroke_m=0.1,
        dead_volume_A_m3=1e-5, dead_volume_B_m3=1e-5, orientation=:positive, environment_spec_A=:atmospheric,
        environment_pressure_A_Pa=101325, environment_spec_B=:atmospheric, environment_pressure_B_Pa=101325,
        hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4, restitution=0.7,
        velocity_tolerance_m_s=0.001, force_tolerance_N=0.001, initial_displacement_m=0, dynamic_compressibility=true,
        initial_pressure_A_Pa=101325, nominal_pressure_A_Pa=101325, initial_pressure_B_Pa=101325,
        initial_temperature_B_K=293.15)

Simscape Double-Acting Actuator (G-IL)이다. 방 A는 등온 액체, 방 B는 기체다. 포트 순서 (A, B, R, C, H) (H는 기체 방).
"""
function DoubleActingActuatorGIL(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, area_B_m2=1e-3, stroke_m=0.1,
        dead_volume_A_m3=1e-5, dead_volume_B_m3=1e-5, orientation=:positive, environment_spec_A=:atmospheric,
        environment_pressure_A_Pa=101325, environment_spec_B=:atmospheric, environment_pressure_B_Pa=101325,
        hard_stop_model=:smooth, stiffness_N_m=1e10, damping_N_s_m=150, transition_m=1e-4, restitution=0.7,
        velocity_tolerance_m_s=0.001, force_tolerance_N=0.001, initial_displacement_m=0, dynamic_compressibility=true,
        initial_pressure_A_Pa=101325, nominal_pressure_A_Pa=101325, initial_pressure_B_Pa=101325,
        initial_temperature_B_K=293.15)
    function make_chamber(k, chamber_orientation, displacement)
        if k == 1
            return TranslationalMechanicalConverterIL(; interface_area_m2=piston_area_A_m2, dead_volume_m3=dead_volume_A_m3,
                orientation=chamber_orientation, initial_displacement_m=displacement, environment_spec=environment_spec_A,
                environment_pressure_Pa=environment_pressure_A_Pa, dynamic_compressibility,
                initial_pressure_Pa=initial_pressure_A_Pa, nominal_pressure_Pa=nominal_pressure_A_Pa)
        end
        return TranslationalMechanicalConverterG(; interface_area_m2=piston_area_B_m2, dead_volume_m3=dead_volume_B_m3,
            area_A_m2=area_B_m2, orientation=chamber_orientation, initial_displacement_m=displacement,
            environment_spec=environment_spec_B, environment_pressure_Pa=environment_pressure_B_Pa,
            initial_pressure_Pa=initial_pressure_B_Pa, initial_temperature_K=initial_temperature_B_K)
    end
    make_stop = linear_stop_maker(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m, initial_displacement_m,
        restitution, velocity_tolerance_m_s, force_tolerance_N)
    return fluid_actuator(make_chamber, 2, stroke_m, orientation, initial_displacement_m, make_stop)
end

"""
    DoubleActingActuatorTLG(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, area_B_m2=1e-3, stroke_m=0.1,
        dead_volume_A_m3=1e-4, dead_volume_B_m3=1e-4, orientation=:positive, environment_spec_A=:atmospheric,
        environment_pressure_A_Pa=101325, environment_spec_B=:atmospheric, environment_pressure_B_Pa=101325,
        hard_stop_model=:smooth, stiffness_N_m=1e6, damping_N_s_m=150, transition_m=1e-4, restitution=0.7,
        velocity_tolerance_m_s=0.001, force_tolerance_N=0.001, initial_displacement_m=0, initial_pressure_A_Pa=101325,
        initial_temperature_A_K=293.15, initial_pressure_B_Pa=101325, initial_temperature_B_K=293.15)

Simscape Double-Acting Actuator (TL-G)이다. 방 A는 열액체, 방 B는 기체다. 포트 순서 (A, B, R, C, HA, HB).
기본값은 R2026a 대화 상자 값이다 (행정 0.1 m, S_B 0.01 m², 사체적 1e-4 m³, 멈춤 강성 1e6 N/m).
문서 쪽 기본값 (행정 0.2 m, S_B 1e-3 m²)과 다르다.
"""
function DoubleActingActuatorTLG(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, area_B_m2=1e-3, stroke_m=0.1,
        dead_volume_A_m3=1e-4, dead_volume_B_m3=1e-4, orientation=:positive, environment_spec_A=:atmospheric,
        environment_pressure_A_Pa=101325, environment_spec_B=:atmospheric, environment_pressure_B_Pa=101325,
        hard_stop_model=:smooth, stiffness_N_m=1e6, damping_N_s_m=150, transition_m=1e-4, restitution=0.7,
        velocity_tolerance_m_s=0.001, force_tolerance_N=0.001, initial_displacement_m=0, initial_pressure_A_Pa=101325,
        initial_temperature_A_K=293.15, initial_pressure_B_Pa=101325, initial_temperature_B_K=293.15)
    function make_chamber(k, chamber_orientation, displacement)
        if k == 1
            return TranslationalMechanicalConverterTL(; interface_area_m2=piston_area_A_m2, dead_volume_m3=dead_volume_A_m3,
                orientation=chamber_orientation, initial_displacement_m=displacement, environment_spec=environment_spec_A,
                environment_pressure_Pa=environment_pressure_A_Pa, initial_pressure_Pa=initial_pressure_A_Pa,
                initial_temperature_K=initial_temperature_A_K)
        end
        return TranslationalMechanicalConverterG(; interface_area_m2=piston_area_B_m2, dead_volume_m3=dead_volume_B_m3,
            area_A_m2=area_B_m2, orientation=chamber_orientation, initial_displacement_m=displacement,
            environment_spec=environment_spec_B, environment_pressure_Pa=environment_pressure_B_Pa,
            initial_pressure_Pa=initial_pressure_B_Pa, initial_temperature_K=initial_temperature_B_K)
    end
    make_stop = linear_stop_maker(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m, initial_displacement_m,
        restitution, velocity_tolerance_m_s, force_tolerance_N)
    return fluid_actuator(make_chamber, 2, stroke_m, orientation, initial_displacement_m, make_stop)
end

"""
    add_component!(network::PhysicalNetwork, name, actuator::FluidActuator, ports...)

작동기를 방 변환기 `name/A` (`name/B`)와 행정 끝 `name/stop`으로 펼쳐 더한다. ports는
IL 단동 (a, r, c), IL 복동 (a, b, r, c), 열 포트가 있는 단동 (a, r, c, h), 복동 (a, b, r, c, ha, hb)다.
방마다 열 포트가 있으면 그 방의 열 마디를 r, c 뒤에 방 순서로 준다 (G-IL은 (a, b, r, c, h)).
더한 부품 번호의 벡터를 반환한다.
"""
function add_component!(network::PhysicalNetwork, name::AbstractString, actuator::FluidActuator{D, N},
        ports::AbstractString...) where {D, N}
    heat = map(actuator_heat_port, actuator.chambers)
    expected = N + 2 + count(heat)
    if length(ports) != expected
        throw(ArgumentError("actuator with $N chamber(s) needs $expected port nodes"))
    end
    r = ports[N + 1]
    c = ports[N + 2]
    labels = ("A", "B")
    indices = Int[]
    heat_index = N + 2
    for k in 1:N
        chamber_name = "$name/$(labels[k])"
        if heat[k]
            heat_index += 1
            push!(indices, add_component!(network, chamber_name, actuator.chambers[k], ports[k], r, c, ports[heat_index]))
        else
            push!(indices, add_component!(network, chamber_name, actuator.chambers[k], ports[k], r, c))
        end
    end
    push!(indices, add_component!(network, "$name/stop", actuator.hard_stop, r, c))
    return indices
end
