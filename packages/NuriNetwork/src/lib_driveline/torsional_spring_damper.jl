# Driveline Torsional Spring-Damper와 Shock Absorber: 스프링, 쿨롱 마찰 또는 감쇠기, 선택 하드 스톱을
# 두 포트 사이에 병렬로 묶은 합성 부품이다 (작업 206, `.ssc` 구성과 같다).
#
# - k > 0이면 스프링 (처음 변형 x₀).
# - 쿨롱 한계 T_c > 0이면 마찰 (운동 한계 T_c, 정지 한계 r T_c, 점성 b), 아니면 감쇠기 (b).
# - 하드 스톱을 켜면 Foundation 하드 스톱 (처음 위치 x₀).

"""
    ConstantFriction(; kinetic_limit, static_ratio=1.1, viscous=0, initial_state=:unlocked)

마찰 한계가 일정한 두 포트 마찰 부품 `ConstantFriction{D}`다 (D는 `MechanicalRotational` 또는 `MechanicalTranslational`).
마찰 핵심은 `FrictionClutch`와 같고 한계는 tK = T_c, tP = r T_c, tM = −r T_c [N·m 또는 N]다.
흐름 q = −τ + b (e_B − e_F)의 점성 계수 b는 0 이상이다. T_c > 0, r ≥ 1이다.
"""
struct ConstantFriction{D} <: FrictionClutch
    kinetic_limit::Float64
    static_ratio::Float64
    viscous::Float64
    initial_locked::Bool

    function ConstantFriction{D}(; kinetic_limit, static_ratio=1.1, viscous=0,
            initial_state=:unlocked) where {D}
        limit = checked_positive_parameter(kinetic_limit, :kinetic_limit)
        ratio = finite_mechanical_parameter(static_ratio, :static_ratio)
        if ratio < 1
            throw(ArgumentError("static_ratio must be at least 1"))
        end
        damping = checked_nonnegative_parameter(viscous, :viscous)
        validate_clutch_initial_state(initial_state)
        return new{D}(limit, ratio, damping, initial_state == :locked)
    end
end

port_domains(::ConstantFriction{D}) where {D} = (D, D)
clutch_viscous_coefficient(component::ConstantFriction) = component.viscous
clutch_initial_locked(component::ConstantFriction) = component.initial_locked

function torque_limits(component::ConstantFriction, point, view)
    static_limit = component.static_ratio * component.kinetic_limit
    return component.kinetic_limit, static_limit, -static_limit
end

"""
    SpringFrictionStop

Torsional Spring-Damper (회전)와 Shock Absorber (병진)의 합성 부품이다. 포트는 (R, C)이고
변형 x = x_R − x_C, 속도 v = v_R − v_C다. 부품은 R과 C 사이에 병렬이다:
스프링 F = k (x − x₀ 기준, 처음 변형 x₀), 쿨롱 한계 T_c > 0이면 마찰 (`ConstantFriction`, 점성 b),
T_c = 0이면 감쇠기 F = b v, 하드 스톱을 켜면 Foundation 하드 스톱.
"""
struct SpringFrictionStop{D} <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}
end

composite_parts(assembly::SpringFrictionStop) = assembly.parts
composite_port_domains(::SpringFrictionStop{D}) where {D} = (D, D)

# 병렬 부품 목록을 만든다. spring, friction_or_damper, stop은 이미 만든 부품 또는 nothing이다.
function spring_friction_stop_parts(spring, friction_or_damper, stop)
    parts = Tuple{String, Component, Tuple}[]
    if spring !== nothing
        push!(parts, ("spring", spring, (1, 2)))
    end
    if friction_or_damper isa FrictionClutch
        push!(parts, ("friction", friction_or_damper, (1, 2)))
    else
        push!(parts, ("damper", friction_or_damper, (1, 2)))
    end
    if stop !== nothing
        push!(parts, ("hard_stop", stop, (1, 2)))
    end
    return parts
end

"""
    TorsionalSpringDamper(; stiffness_N_m_rad=1000, damping_N_m_s_rad=10, coulomb_torque_N_m=0,
                          static_kinetic_ratio=1.1, initial_deflection_rad=0, hard_stop=false,
                          upper_bound_rad=10π/180, lower_bound_rad=-10π/180, stop_model=:smooth,
                          stop_stiffness_N_m_rad=1e6, stop_damping_N_m_s_rad=10, transition_rad=1e-3,
                          restitution=0.7, stop_velocity_tolerance_rad_s=0.1, stop_torque_tolerance_N_m=1e-3)

Simscape Driveline Torsional Spring-Damper (`SpringFrictionStop{MechanicalRotational}`). 포트 (R, C).
토크 τ = k φ + (T_c > 0이면 쿨롱 마찰 + 점성 b ω, 아니면 b ω) + 하드 스톱이다.
k ≥ 0, b ≥ 0, T_c ≥ 0, r > 1, x_low < x_up이다.
"""
function TorsionalSpringDamper(; stiffness_N_m_rad=1000, damping_N_m_s_rad=10, coulomb_torque_N_m=0,
        static_kinetic_ratio=1.1, initial_deflection_rad=0, hard_stop=false, upper_bound_rad=10pi / 180,
        lower_bound_rad=-10pi / 180, stop_model=:smooth, stop_stiffness_N_m_rad=1e6, stop_damping_N_m_s_rad=10,
        transition_rad=1e-3, restitution=0.7, stop_velocity_tolerance_rad_s=0.1, stop_torque_tolerance_N_m=1e-3)
    stiffness = checked_nonnegative_parameter(stiffness_N_m_rad, :stiffness_N_m_rad)
    damping = checked_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad)
    coulomb = checked_nonnegative_parameter(coulomb_torque_N_m, :coulomb_torque_N_m)
    if static_kinetic_ratio <= 1
        throw(ArgumentError("static_kinetic_ratio must be greater than 1"))
    end
    spring = nothing
    if stiffness > 0
        spring = RotationalSpring(; stiffness_N_m_rad=stiffness, initial_deformation_rad=initial_deflection_rad)
    end
    if coulomb > 0
        friction_or_damper = ConstantFriction{MechanicalRotational}(; kinetic_limit=coulomb,
            static_ratio=static_kinetic_ratio, viscous=damping)
    else
        friction_or_damper = RotationalDamper(; damping_N_m_s_rad=damping)
    end
    stop = nothing
    if hard_stop
        stop = RotationalHardStop(; upper_bound_rad, lower_bound_rad, model=stop_model,
            upper_stiffness_N_m_rad=stop_stiffness_N_m_rad, lower_stiffness_N_m_rad=stop_stiffness_N_m_rad,
            upper_damping_N_m_s_rad=stop_damping_N_m_s_rad, lower_damping_N_m_s_rad=stop_damping_N_m_s_rad,
            transition_rad, initial_angle_rad=initial_deflection_rad, restitution,
            velocity_tolerance_rad_s=stop_velocity_tolerance_rad_s, torque_tolerance_N_m=stop_torque_tolerance_N_m)
    end
    return SpringFrictionStop{MechanicalRotational}(spring_friction_stop_parts(spring, friction_or_damper, stop))
end

"""
    ShockAbsorber(; stiffness_N_m=1e4, damping_N_s_m=100, coulomb_force_N=0, static_kinetic_ratio=1.1,
                  initial_deformation_m=0, hard_stop=false, upper_bound_m=0.1, lower_bound_m=-0.1,
                  stop_model=:smooth, stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e4, transition_m=1e-4,
                  restitution=0.7, stop_velocity_tolerance_m_s=1e-3, stop_force_tolerance_N=1e-3)

Simscape Driveline Shock Absorber (`SpringFrictionStop{MechanicalTranslational}`). 포트 (R, C).
힘 F = k x + (F_c > 0이면 쿨롱 마찰 + 점성 b v, 아니면 b v) + 하드 스톱이다.
"""
function ShockAbsorber(; stiffness_N_m=1e4, damping_N_s_m=100, coulomb_force_N=0, static_kinetic_ratio=1.1,
        initial_deformation_m=0, hard_stop=false, upper_bound_m=0.1, lower_bound_m=-0.1, stop_model=:smooth,
        stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e4, transition_m=1e-4, restitution=0.7,
        stop_velocity_tolerance_m_s=1e-3, stop_force_tolerance_N=1e-3)
    stiffness = checked_nonnegative_parameter(stiffness_N_m, :stiffness_N_m)
    damping = checked_nonnegative_parameter(damping_N_s_m, :damping_N_s_m)
    coulomb = checked_nonnegative_parameter(coulomb_force_N, :coulomb_force_N)
    if static_kinetic_ratio <= 1
        throw(ArgumentError("static_kinetic_ratio must be greater than 1"))
    end
    spring = nothing
    if stiffness > 0
        spring = TranslationalSpring(; stiffness_N_m=stiffness, initial_deformation_m)
    end
    if coulomb > 0
        friction_or_damper = ConstantFriction{MechanicalTranslational}(; kinetic_limit=coulomb,
            static_ratio=static_kinetic_ratio, viscous=damping)
    else
        friction_or_damper = TranslationalDamper(; damping_N_s_m=damping)
    end
    stop = nothing
    if hard_stop
        stop = TranslationalHardStop(; upper_bound_m, lower_bound_m, model=stop_model,
            upper_stiffness_N_m=stop_stiffness_N_m, lower_stiffness_N_m=stop_stiffness_N_m,
            upper_damping_N_s_m=stop_damping_N_s_m, lower_damping_N_s_m=stop_damping_N_s_m, transition_m,
            initial_position_m=initial_deformation_m, restitution, velocity_tolerance_m_s=stop_velocity_tolerance_m_s,
            force_tolerance_N=stop_force_tolerance_N)
    end
    return SpringFrictionStop{MechanicalTranslational}(spring_friction_stop_parts(spring, friction_or_damper, stop))
end
