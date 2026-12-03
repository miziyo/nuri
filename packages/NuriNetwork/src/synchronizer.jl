# Simscape Driveline Synchronizer와 Double-Sided Synchronizer를 합성 부품으로 정의한다 (작업 046).
# 두 블록은 자기 식이 없다. 기존 Dog Clutch (세 모델), Cone Clutch (conserving), Translational Detent를 잇는다
# (Simscape R2026a `sdl/+sdl/+clutches/synchronizer.ssc`, `double_sided_synchronizer.ssc`, prototypes/046-synchronizer/notes.md).
#
# Synchronizer: dog (H, R, S), cone (B = R, F = H, S = 안쪽 마디 sc), detent (R = S, C = sc).
# Double-Sided Synchronizer: dog A (HA, R, S), cone A (R, HA, sc), dog B (HB, R, S), cone B (R, HB, sc), detent (S, sc).
# 안쪽 마디 sc는 cone 링의 직선 속도 마디이고 바깥으로 나가지 않는다.

# Synchronizer가 쓰는 Dog Clutch 세 모델이다 (모두 conserving 변속 연결).
const SynchronizerDogClutch = Union{FrictionDogClutch{:conserving}, BacklashDogClutch{:conserving}, ModalDogClutch}

# 합성 부품 매개변수의 검사다. parameters는 모든 실수 키워드를 담은 NamedTuple이다.
# 1. 모든 값은 유한해야 한다. 단 `engagement_speed_rad_s`와 `engagement_threshold_rad_s`는 Inf를 허용하고
#    NaN만 오류다 (하위 Dog Clutch 부품과 같다: Inf는 속도 조건 없음).
# 2. Simscape의 `assert`: dog 연결 점성 ≥ 0, dog 간격 > cone 간격 > 0, 멈춤 강성과 감쇠 > 0.
#    dog 모델과 상관없이 검사한다 (Simscape와 같다).
# 3. detent의 peak > 0, 폭 > 0 (037 peak 방식과 같은 문장).
# 그 밖의 검사는 하위 부품 생성자가 한다.
function validate_synchronizer_parameters(parameters)
    for (name, value) in pairs(parameters)
        if name in (:engagement_speed_rad_s, :engagement_threshold_rad_s)
            if isnan(value)
                throw(ArgumentError("$name must not be NaN"))
            end
        else
            finite_mechanical_parameter(value, name)
        end
    end
    if parameters.dog_linkage_viscous_N_s_m < 0
        throw(ArgumentError("dog_linkage_viscous_N_s_m must be nonnegative"))
    end
    if parameters.dog_ring_hub_gap_m <= parameters.cone_ring_hub_gap_m
        throw(ArgumentError("dog_ring_hub_gap_m must exceed cone_ring_hub_gap_m"))
    end
    if parameters.cone_ring_hub_gap_m <= 0
        throw(ArgumentError("cone_ring_hub_gap_m must be positive"))
    end
    if parameters.dog_stop_stiffness_N_m <= 0
        throw(ArgumentError("dog_stop_stiffness_N_m must be positive"))
    end
    if parameters.cone_stop_stiffness_N_m <= 0
        throw(ArgumentError("cone_stop_stiffness_N_m must be positive"))
    end
    if parameters.dog_stop_damping_N_s_m <= 0
        throw(ArgumentError("dog_stop_damping_N_s_m must be positive"))
    end
    if parameters.cone_stop_damping_N_s_m <= 0
        throw(ArgumentError("cone_stop_damping_N_s_m must be positive"))
    end
    if parameters.peak_force_N <= 0
        throw(ArgumentError("peak must be positive"))
    end
    if parameters.notch_width_m <= 0
        throw(ArgumentError("notch width must be positive"))
    end
    return nothing
end

# dog 모델에 맞는 Dog Clutch 하나를 만든다. parameters는 두 합성 부품이 함께 쓰는 값이고,
# 아래 다섯은 dog마다 다른 값이다 (Double-Sided는 A와 B가 방향, 점성, 처음 상태가 다르다).
# - `:clutch`는 잠김 표시 initial_engaged를 받는다.
# - `:backlash`와 `:dynamicmodal`은 잠김 표시를 받지 않는다. 결합은 위치로 정해진다 (Simscape 시험 SI1, SI3 = SI4).
# - `:dynamicmodal`은 링 점성이 engaged와 disengaged 두 값이라 linkage_viscous_N_s_m을 받지 않는다.
function synchronizer_dog_part(parameters, dog_model; direction, back_stop, linkage_viscous_N_s_m,
        initial_engaged, initial_angle_rad)
    if dog_model == :clutch
        return FrictionDogClutch(; shift_linkage=:conserving,
            max_torque_N_m=parameters.max_torque_N_m,
            mean_radius_m=parameters.mean_radius_m,
            ring_hub_gap_m=parameters.dog_ring_hub_gap_m,
            tooth_height_m=parameters.tooth_height_m,
            engagement_overlap_m=parameters.engagement_overlap_m,
            initial_engaged=initial_engaged,
            back_stop=back_stop,
            stop_stiffness_N_m=parameters.dog_stop_stiffness_N_m,
            stop_damping_N_s_m=parameters.dog_stop_damping_N_s_m,
            linkage_viscous_N_s_m=linkage_viscous_N_s_m,
            engagement_speed_rad_s=parameters.engagement_speed_rad_s,
            direction=direction,
            initial_position_m=parameters.dog_initial_position_m)
    elseif dog_model == :backlash
        return BacklashDogClutch(; shift_linkage=:conserving,
            stiffness_N_m_rad=parameters.stiffness_N_m_rad,
            damping_N_m_s_rad=parameters.damping_N_m_s_rad,
            backlash_rad=parameters.backlash_rad,
            tooth_count=parameters.tooth_count,
            ring_hub_gap_m=parameters.dog_ring_hub_gap_m,
            tooth_height_m=parameters.tooth_height_m,
            engagement_overlap_m=parameters.engagement_overlap_m,
            initial_angle_rad=initial_angle_rad,
            mean_radius_m=parameters.mean_radius_m,
            tooth_friction_coefficient=parameters.tooth_friction_coefficient,
            stop_stiffness_N_m=parameters.dog_stop_stiffness_N_m,
            stop_damping_N_s_m=parameters.dog_stop_damping_N_s_m,
            linkage_viscous_N_s_m=linkage_viscous_N_s_m,
            back_stop=back_stop,
            engagement_speed_rad_s=parameters.engagement_speed_rad_s,
            direction=direction,
            initial_position_m=parameters.dog_initial_position_m)
    end
    return ModalDogClutch(;
        engagement_threshold_rad_s=parameters.engagement_threshold_rad_s,
        ring_hub_gap_m=parameters.dog_ring_hub_gap_m,
        tooth_height_m=parameters.tooth_height_m,
        engagement_overlap_m=parameters.engagement_overlap_m,
        back_stop=back_stop,
        engaged_viscous_N_s_m=parameters.engaged_viscous_N_s_m,
        disengaged_viscous_N_s_m=parameters.disengaged_viscous_N_s_m,
        velocity_tolerance_m_s=parameters.velocity_tolerance_m_s,
        force_tolerance_N=parameters.force_tolerance_N,
        direction=direction,
        block_stiffness_N_m=parameters.block_stiffness_N_m,
        block_damping_N_s_m=parameters.block_damping_N_s_m,
        initial_position_m=parameters.dog_initial_position_m)
end

# Cone Clutch (conserving) 하나를 만든다. 링 점성 계수는 0이다 (Simscape의 `visc_fric_transl = 0`).
function synchronizer_cone_part(parameters; initial_locked, direction, back_stop)
    if initial_locked
        cone_state = :locked
    else
        cone_state = :unlocked
    end
    return ConeClutch(; shift_linkage=:conserving,
        outer_diameter_m=parameters.outer_diameter_m,
        inner_diameter_m=parameters.inner_diameter_m,
        cone_half_angle_rad=parameters.cone_half_angle_rad,
        static_coefficient=parameters.static_coefficient,
        kinetic_coefficient=parameters.kinetic_coefficient,
        threshold_force_N=parameters.threshold_force_N,
        initial_state=cone_state,
        back_stop=back_stop,
        ring_hub_gap_m=parameters.cone_ring_hub_gap_m,
        stop_stiffness_N_m=parameters.cone_stop_stiffness_N_m,
        stop_damping_N_s_m=parameters.cone_stop_damping_N_s_m,
        linkage_viscous_N_s_m=0.0,
        direction=direction,
        initial_position_m=parameters.cone_initial_position_m)
end

# Translational Detent를 `:tlu` 표 12점으로 만든다. 037의 peak 방식 13점에서 가운데 점 (0, 0)을 뺀 표다.
#
#     x_j = ξ_j W/2,   F_j = η_j F_pk   (W = notch_width_m, F_pk = peak_force_N)
#
# 힘 곡선은 peak 방식과 같다 (가운데 점 양쪽의 기울기가 같아서 그 점은 꺾임이 아니다).
# 마찰 기준 힘 max |F_j|도 F_pk로 같다. 가운데 점을 빼는 이유는, 그 점에 정확히 선 detent가
# 한 사건에 표 구간을 둘 이상 건너는 결함을 피하기 위해서다 (044 문제 0.10).
# 처음 위치는 dog와 cone의 처음 위치 차이 x0 = X_dog − X_cone이다 (상대 위치는 R − C = S − sc).
function synchronizer_detent_part(parameters)
    center_knot = findfirst(iszero, DETENT_NOTCH_POSITION_RATIOS)
    position_ratios = deleteat!(copy(DETENT_NOTCH_POSITION_RATIOS), center_knot)
    force_ratios = deleteat!(copy(DETENT_NOTCH_VALUE_RATIOS), center_knot)
    return TranslationalDetent(; parameterization=:tlu,
        relative_positions_m=position_ratios .* (parameters.notch_width_m / 2),
        forces_N=force_ratios .* parameters.peak_force_N,
        interpolation=:linear,
        viscous_N_s_m=parameters.detent_viscous_N_s_m,
        friction_ratio=parameters.friction_ratio,
        threshold_velocity_m_s=parameters.threshold_velocity_m_s,
        initial_position_m=parameters.dog_initial_position_m - parameters.cone_initial_position_m)
end

"""
    Synchronizer(; dog_model=:clutch, outer_diameter_m=0.15, inner_diameter_m=0.1, cone_half_angle_rad=12π/180,
                 static_coefficient=0.35, kinetic_coefficient=0.3, threshold_force_N=1, mean_radius_m=0.05,
                 max_torque_N_m=1000, tooth_count=6, backlash_rad=10π/180, stiffness_N_m_rad=1e7,
                 damping_N_m_s_rad=100, tooth_friction_coefficient=0.05, initial_angle_rad=0,
                 engagement_threshold_rad_s=5·2π/60, engaged_viscous_N_s_m=100, disengaged_viscous_N_s_m=50,
                 velocity_tolerance_m_s=0.1, force_tolerance_N=0.001, block_stiffness_N_m=1e7,
                 block_damping_N_s_m=300, peak_force_N=500, notch_width_m=0.003, detent_viscous_N_s_m=0.1,
                 friction_ratio=0.01, threshold_velocity_m_s=0.05, direction=:positive,
                 engagement_speed_rad_s=Inf, dog_ring_hub_gap_m=0.005, engagement_overlap_m=0.003,
                 tooth_height_m=0.01, cone_ring_hub_gap_m=0.003, back_stop=true, dog_stop_stiffness_N_m=1e6,
                 cone_stop_stiffness_N_m=1e6, dog_stop_damping_N_s_m=1e3, cone_stop_damping_N_s_m=1e3,
                 dog_linkage_viscous_N_s_m=100, initial_state=:unlocked, dog_initial_position_m=0,
                 cone_initial_position_m=0)

Simscape Synchronizer다. 합성 부품 (`CompositeComponent`)이라서 자기 식이 없고, `add_component!`가
하위 부품 셋과 안쪽 마디 `sc`를 회로망에 펼친다. 바깥 포트는 H (1번, 회전), R (2번, 회전), S (3번, 직선)이다.

    dog    = Dog Clutch (H, R, S)         `dog_model`이 `:clutch`, `:backlash`, `:dynamicmodal` 중 하나
    cone   = Cone Clutch (B = R, F = H, S = sc)
    detent = Translational Detent (R = S, C = sc)

회로망 출력은 부품 순서의 [X1 = dog X, X2 = cone X]다 (detent는 출력이 없다). 하위 부품 이름은
`"name/dog"`, `"name/cone"`, `"name/detent"`이고 안쪽 마디는 `"name/sc"`다.

detent는 `:tlu` 표 12점이다 (W = `notch_width_m`, F_pk = `peak_force_N`).

    x_j = ξ_j W/2,   F_j = η_j F_pk,   ξ_j ∈ {−1, −5/6, …, −1/6, 1/6, …, 5/6, 1}
    F = F_d(x) + μ_v v + r_f F_pk tanh(4 v / v_thr),   x0 = X_dog(0) − X_cone(0)

곡선 F_d는 037의 peak 방식 13점과 같다. 가운데 점 (0, 0)만 뺐다.

하위 부품으로 가는 매개변수는 Simscape 기본값 (SI 단위)이다. dog와 cone이 `direction`, `back_stop`,
`engagement_speed_rad_s`, `tooth_height_m`, `engagement_overlap_m`을 함께 쓴다.
dog 간격은 `dog_ring_hub_gap_m`, cone 간격은 `cone_ring_hub_gap_m`이고 cone 링 점성은 0이다.
`dog_model`에 따라 쓰는 키워드가 다르다 (`FrictionDogClutch`는 `max_torque_N_m`, `BacklashDogClutch`는 `tooth_count`부터
`initial_angle_rad`까지, `ModalDogClutch`는 `engagement_threshold_rad_s`부터 `block_damping_N_s_m`까지).

`initial_state`는 `:unlocked`, `:cone_locked`, `:locked` 중 하나다. cone은 `:cone_locked`와 `:locked`에서
처음 잠김이다. `:clutch` dog는 `:locked`에서 처음 잠김 (`initial_engaged`)이다. `:backlash`와 `:dynamicmodal`
dog는 잠김 표시를 받지 않고 처음 결합이 위치로 정해진다.

검사 (하위 부품을 만들기 전): `dog_model`과 `initial_state`가 허용 값 중 하나, 모든 실수가 유한
(`engagement_speed_rad_s`와 `engagement_threshold_rad_s`는 Inf 허용), `dog_linkage_viscous_N_s_m ≥ 0`,
`dog_ring_hub_gap_m > cone_ring_hub_gap_m > 0`, 멈춤 강성과 감쇠 네 개 > 0, `peak_force_N > 0`, `notch_width_m > 0`.
나머지는 하위 부품 생성자가 검사한다.
"""
struct Synchronizer <: CompositeComponent
    dog::SynchronizerDogClutch
    cone::ConeClutch{:conserving}
    detent::TranslationalDetent

    function Synchronizer(; dog_model=:clutch, outer_diameter_m=0.15, inner_diameter_m=0.1,
            cone_half_angle_rad=12 * pi / 180, static_coefficient=0.35, kinetic_coefficient=0.3,
            threshold_force_N=1, mean_radius_m=0.05, max_torque_N_m=1000, tooth_count=6,
            backlash_rad=10 * pi / 180, stiffness_N_m_rad=1e7, damping_N_m_s_rad=100,
            tooth_friction_coefficient=0.05, initial_angle_rad=0, engagement_threshold_rad_s=5 * 2pi / 60,
            engaged_viscous_N_s_m=100, disengaged_viscous_N_s_m=50, velocity_tolerance_m_s=0.1,
            force_tolerance_N=0.001, block_stiffness_N_m=1e7, block_damping_N_s_m=300, peak_force_N=500,
            notch_width_m=0.003, detent_viscous_N_s_m=0.1, friction_ratio=0.01, threshold_velocity_m_s=0.05,
            direction=:positive, engagement_speed_rad_s=Inf, dog_ring_hub_gap_m=0.005,
            engagement_overlap_m=0.003, tooth_height_m=0.01, cone_ring_hub_gap_m=0.003, back_stop=true,
            dog_stop_stiffness_N_m=1e6, cone_stop_stiffness_N_m=1e6, dog_stop_damping_N_s_m=1e3,
            cone_stop_damping_N_s_m=1e3, dog_linkage_viscous_N_s_m=100, initial_state=:unlocked,
            dog_initial_position_m=0, cone_initial_position_m=0)
        if dog_model ∉ (:clutch, :backlash, :dynamicmodal)
            throw(ArgumentError("dog_model must be :clutch, :backlash or :dynamicmodal"))
        end
        if initial_state ∉ (:unlocked, :cone_locked, :locked)
            throw(ArgumentError("initial_state must be :unlocked, :cone_locked or :locked"))
        end
        parameters = (; outer_diameter_m, inner_diameter_m, cone_half_angle_rad, static_coefficient,
            kinetic_coefficient, threshold_force_N, mean_radius_m, max_torque_N_m, tooth_count, backlash_rad,
            stiffness_N_m_rad, damping_N_m_s_rad, tooth_friction_coefficient, initial_angle_rad,
            engagement_threshold_rad_s, engaged_viscous_N_s_m, disengaged_viscous_N_s_m,
            velocity_tolerance_m_s, force_tolerance_N, block_stiffness_N_m, block_damping_N_s_m, peak_force_N,
            notch_width_m, detent_viscous_N_s_m, friction_ratio, threshold_velocity_m_s, engagement_speed_rad_s,
            dog_ring_hub_gap_m, engagement_overlap_m, tooth_height_m, cone_ring_hub_gap_m,
            dog_stop_stiffness_N_m, cone_stop_stiffness_N_m, dog_stop_damping_N_s_m, cone_stop_damping_N_s_m,
            dog_linkage_viscous_N_s_m, dog_initial_position_m, cone_initial_position_m)
        validate_synchronizer_parameters(parameters)

        # 처음 상태: dog는 :locked일 때만 잠김 표시를 받고, cone은 :cone_locked와 :locked에서 잠김이다.
        dog_engaged = initial_state == :locked
        cone_locked = initial_state in (:cone_locked, :locked)

        dog = synchronizer_dog_part(parameters, dog_model; direction=direction, back_stop=back_stop,
            linkage_viscous_N_s_m=dog_linkage_viscous_N_s_m, initial_engaged=dog_engaged,
            initial_angle_rad=initial_angle_rad)
        cone = synchronizer_cone_part(parameters; initial_locked=cone_locked, direction=direction,
            back_stop=back_stop)
        detent = synchronizer_detent_part(parameters)
        return new(dog, cone, detent)
    end
end

composite_port_domains(::Synchronizer) = (MechanicalRotational, MechanicalRotational, MechanicalTranslational)

# 하위 부품과 포트 연결. 포트 번호는 H 1, R 2, S 3이고 "sc"는 안쪽 마디다.
function composite_parts(synchronizer::Synchronizer)
    return Tuple{String, Component, Tuple}[
        ("dog", synchronizer.dog, (1, 2, 3)),
        ("cone", synchronizer.cone, (2, 1, "sc")),
        ("detent", synchronizer.detent, (3, "sc")),
    ]
end

"""
    DoubleSidedSynchronizer(; dog_model=:clutch, outer_diameter_m=0.15, inner_diameter_m=0.1,
                            cone_half_angle_rad=12π/180, static_coefficient=0.35, kinetic_coefficient=0.3,
                            threshold_force_N=1, mean_radius_m=0.05, max_torque_N_m=1000, tooth_count=6,
                            backlash_rad=10π/180, stiffness_N_m_rad=1e7, damping_N_m_s_rad=100,
                            tooth_friction_coefficient=0.05, initial_angle_a_rad=0, initial_angle_b_rad=0,
                            engagement_threshold_rad_s=5·2π/60, engaged_viscous_N_s_m=100,
                            disengaged_viscous_N_s_m=50, velocity_tolerance_m_s=0.1, force_tolerance_N=0.001,
                            block_stiffness_N_m=1e7, block_damping_N_s_m=300, peak_force_N=500,
                            notch_width_m=0.003, detent_viscous_N_s_m=0.1, friction_ratio=0.01,
                            threshold_velocity_m_s=0.05, engagement_speed_rad_s=Inf, dog_ring_hub_gap_m=0.005,
                            engagement_overlap_m=0.003, tooth_height_m=0.01, cone_ring_hub_gap_m=0.003,
                            dog_stop_stiffness_N_m=1e6, cone_stop_stiffness_N_m=1e6, dog_stop_damping_N_s_m=1e3,
                            cone_stop_damping_N_s_m=1e3, dog_linkage_viscous_N_s_m=100, initial_state=:unlocked,
                            dog_initial_position_m=0, cone_initial_position_m=0)

Simscape Double-Sided Synchronizer다. 합성 부품이라서 자기 식이 없고, `add_component!`가 하위 부품 다섯과
안쪽 마디 `sc`를 펼친다. 바깥 포트는 HA (1번, 회전), R (2번, 회전), HB (3번, 회전), S (4번, 직선)이다.

    dog_a  = Dog Clutch (HA, R, S),  direction :negative       cone_a = Cone Clutch (B = R, F = HA, S = sc)
    dog_b  = Dog Clutch (HB, R, S),  direction :positive       cone_b = Cone Clutch (B = R, F = HB, S = sc)
    detent = Translational Detent (R = S, C = sc)

회로망 출력은 부품 순서의 [dog A X (X1), cone A X (X2), dog B X, cone B X]다. 하위 부품 이름은
`"name/dog_a"`, `"name/cone_a"`, `"name/dog_b"`, `"name/cone_b"`, `"name/detent"`다.

네 부품 모두 `back_stop`이 없다. clutch와 backlash dog의 링 점성은 A, B에 반씩 준다
(b = `dog_linkage_viscous_N_s_m` / 2). dynamicmodal의 engaged와 disengaged 점성은 반으로 나누지 않는다.
네 부품은 같은 처음 위치를 쓴다 (dog A, B는 `dog_initial_position_m`, cone A, B는 `cone_initial_position_m`).
detent는 `Synchronizer`와 같은 `:tlu` 표 12점이고 처음 위치는 x0 = X_dog(0) − X_cone(0)다.
Simscape는 두 dog가 같은 처음 위치를 반대 방향으로 쓰므로 dog 처음 위치를 0으로 두어야 하고,
잠긴 cone은 |X0| ≥ cone 간격이어야 한다. 하위 부품 검사가 같은 경우를 오류로 낸다.

`initial_state`는 `:locked_a`, `:cone_locked_a`, `:unlocked`, `:cone_locked_b`, `:locked_b` 중 하나다.
cone A는 `:locked_a`, `:cone_locked_a`에서, cone B는 `:cone_locked_b`, `:locked_b`에서 처음 잠김이다.
`:clutch` dog A는 `:locked_a`에서, dog B는 `:locked_b`에서 처음 잠김 (`initial_engaged`)이다.
`initial_angle_a_rad`, `initial_angle_b_rad`는 backlash dog A, B의 처음 각이다.

검사는 `Synchronizer`와 같다 (`initial_state`는 다섯 값 중 하나).
"""
struct DoubleSidedSynchronizer <: CompositeComponent
    dog_a::SynchronizerDogClutch
    cone_a::ConeClutch{:conserving}
    dog_b::SynchronizerDogClutch
    cone_b::ConeClutch{:conserving}
    detent::TranslationalDetent

    function DoubleSidedSynchronizer(; dog_model=:clutch, outer_diameter_m=0.15, inner_diameter_m=0.1,
            cone_half_angle_rad=12 * pi / 180, static_coefficient=0.35, kinetic_coefficient=0.3,
            threshold_force_N=1, mean_radius_m=0.05, max_torque_N_m=1000, tooth_count=6,
            backlash_rad=10 * pi / 180, stiffness_N_m_rad=1e7, damping_N_m_s_rad=100,
            tooth_friction_coefficient=0.05, initial_angle_a_rad=0, initial_angle_b_rad=0,
            engagement_threshold_rad_s=5 * 2pi / 60, engaged_viscous_N_s_m=100, disengaged_viscous_N_s_m=50,
            velocity_tolerance_m_s=0.1, force_tolerance_N=0.001, block_stiffness_N_m=1e7,
            block_damping_N_s_m=300, peak_force_N=500, notch_width_m=0.003, detent_viscous_N_s_m=0.1,
            friction_ratio=0.01, threshold_velocity_m_s=0.05, engagement_speed_rad_s=Inf,
            dog_ring_hub_gap_m=0.005, engagement_overlap_m=0.003, tooth_height_m=0.01,
            cone_ring_hub_gap_m=0.003, dog_stop_stiffness_N_m=1e6, cone_stop_stiffness_N_m=1e6,
            dog_stop_damping_N_s_m=1e3, cone_stop_damping_N_s_m=1e3, dog_linkage_viscous_N_s_m=100,
            initial_state=:unlocked, dog_initial_position_m=0, cone_initial_position_m=0)
        if dog_model ∉ (:clutch, :backlash, :dynamicmodal)
            throw(ArgumentError("dog_model must be :clutch, :backlash or :dynamicmodal"))
        end
        if initial_state ∉ (:locked_a, :cone_locked_a, :unlocked, :cone_locked_b, :locked_b)
            throw(ArgumentError(
                "initial_state must be :locked_a, :cone_locked_a, :unlocked, :cone_locked_b or :locked_b"))
        end
        parameters = (; outer_diameter_m, inner_diameter_m, cone_half_angle_rad, static_coefficient,
            kinetic_coefficient, threshold_force_N, mean_radius_m, max_torque_N_m, tooth_count, backlash_rad,
            stiffness_N_m_rad, damping_N_m_s_rad, tooth_friction_coefficient, initial_angle_a_rad,
            initial_angle_b_rad, engagement_threshold_rad_s, engaged_viscous_N_s_m, disengaged_viscous_N_s_m,
            velocity_tolerance_m_s, force_tolerance_N, block_stiffness_N_m, block_damping_N_s_m, peak_force_N,
            notch_width_m, detent_viscous_N_s_m, friction_ratio, threshold_velocity_m_s, engagement_speed_rad_s,
            dog_ring_hub_gap_m, engagement_overlap_m, tooth_height_m, cone_ring_hub_gap_m,
            dog_stop_stiffness_N_m, cone_stop_stiffness_N_m, dog_stop_damping_N_s_m, cone_stop_damping_N_s_m,
            dog_linkage_viscous_N_s_m, dog_initial_position_m, cone_initial_position_m)
        validate_synchronizer_parameters(parameters)

        # 처음 상태: dog A, B는 각자의 :locked 상태에서만 잠김 표시를 받는다. cone은 같은 쪽의 두 상태에서 잠김이다.
        dog_a_engaged = initial_state == :locked_a
        dog_b_engaged = initial_state == :locked_b
        cone_a_locked = initial_state in (:locked_a, :cone_locked_a)
        cone_b_locked = initial_state in (:cone_locked_b, :locked_b)

        # Simscape는 dog 연결 점성을 A와 B에 반씩 준다.
        half_linkage_viscous_N_s_m = dog_linkage_viscous_N_s_m / 2

        dog_a = synchronizer_dog_part(parameters, dog_model; direction=:negative, back_stop=false,
            linkage_viscous_N_s_m=half_linkage_viscous_N_s_m, initial_engaged=dog_a_engaged,
            initial_angle_rad=initial_angle_a_rad)
        cone_a = synchronizer_cone_part(parameters; initial_locked=cone_a_locked, direction=:negative,
            back_stop=false)
        dog_b = synchronizer_dog_part(parameters, dog_model; direction=:positive, back_stop=false,
            linkage_viscous_N_s_m=half_linkage_viscous_N_s_m, initial_engaged=dog_b_engaged,
            initial_angle_rad=initial_angle_b_rad)
        cone_b = synchronizer_cone_part(parameters; initial_locked=cone_b_locked, direction=:positive,
            back_stop=false)
        detent = synchronizer_detent_part(parameters)
        return new(dog_a, cone_a, dog_b, cone_b, detent)
    end
end

function composite_port_domains(::DoubleSidedSynchronizer)
    return (MechanicalRotational, MechanicalRotational, MechanicalRotational, MechanicalTranslational)
end

# 하위 부품과 포트 연결. 포트 번호는 HA 1, R 2, HB 3, S 4이고 "sc"는 안쪽 마디다.
function composite_parts(synchronizer::DoubleSidedSynchronizer)
    return Tuple{String, Component, Tuple}[
        ("dog_a", synchronizer.dog_a, (1, 2, 4)),
        ("cone_a", synchronizer.cone_a, (2, 1, "sc")),
        ("dog_b", synchronizer.dog_b, (3, 2, 4)),
        ("cone_b", synchronizer.cone_b, (2, 3, "sc")),
        ("detent", synchronizer.detent, (4, "sc")),
    ]
end
