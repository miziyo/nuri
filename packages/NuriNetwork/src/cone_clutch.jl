# Simscape Driveline Cone Clutch를 마찰 클러치 핵심 (friction_clutches.jl)의 일곱 번째 블록으로 구현한다.
# 안쪽 부품은 점성 0인 Loaded-Contact Rotational Friction과 같고, 유효 반지름 r [m]과 수직력 N [N]만
# 원뿔 기하와 변속 연결에서 계산한다.
#
# 변속 연결 두 가지:
# - ConeClutch{:ps}: 입력 N [N]을 수직력으로 쓴다. 032 마찰 클러치의 일반 함수를 그대로 쓴다.
# - ConeClutch{:conserving}: 직선 포트 S와 연결 위치 상태 x [m]을 가진다. 접촉 힘의 꺾임과 불연속을
#   연결 모드 l로 나누고, 클러치 모드 c와 함께 정수 하나로 묶는다: mode = 10 (l + 1) + (c + 1).
#   클러치 모드 c는 032와 같다 (1, −1 미끄럼, 0 잠김, 2 자유, 3 시험).
#   연결 모드 l: −1 뒤 접촉, 0 빈 구간, 1 링 접촉이고 N < N_min, 2 링 접촉이고 N ≥ N_min.
#   감시 함수 1, 2는 연결 모드, 3~5는 클러치 모드를 따라간다. l ≠ 2에서 미끄럼 중이면 3~5를 끈다.
#   토크 ±tK = 0이라 방향은 결과에 영향이 없고, 반올림 미끄럼의 부호는 풀이 방법마다 다른 사건을 만든다.
#   l = 2에 들어갈 때 사건 점의 미끄럼으로 잠김 또는 미끄럼 방향을 정한다.

"""
    cone_effective_radius(outer_diameter_m, inner_diameter_m, cone_half_angle_rad)

원뿔 접촉면의 유효 반지름 r [m]을 반환한다.

    r = (d_o³ − d_i³) / (d_o² − d_i²) / (3 sin θ)

d_o와 d_i는 바깥·안 지름 [m], θ는 원뿔 반각 [rad]이다. 계산 순서를 이 식 그대로 쓴다.
"""
function cone_effective_radius(outer_diameter_m, inner_diameter_m, cone_half_angle_rad)
    return (outer_diameter_m^3 - inner_diameter_m^3) / (outer_diameter_m^2 - inner_diameter_m^2) /
        (3 * sin(cone_half_angle_rad))
end

"""
    ConeClutch(; shift_linkage=:ps, outer_diameter_m=0.15, inner_diameter_m=0.1,
               cone_half_angle_rad=12π/180, static_coefficient=0.35, kinetic_coefficient=0.3,
               threshold_force_N=1, initial_state=:unlocked, back_stop=true, ring_hub_gap_m=0.003,
               stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3, linkage_viscous_N_s_m=100,
               direction=:positive, initial_position_m=0)

회전 포트 (B, F)의 Cone Clutch다. 유효 반지름은

    r = (d_o³ − d_i³) / (d_o² − d_i²) / (3 sin θ)  [m]

이고 (d_o, d_i는 바깥·안 지름 [m], θ는 원뿔 반각 [rad]) 한계는 `LoadedContactRotationalFriction`과 같다.

    s = (N − N_min) r  [N ≥ N_min, 0 그 밖],  tK = μ_k s,  tP = μ_s s,  tM = −μ_s s  [N·m]

점성 계수는 0이다 (Simscape 소스가 0으로 고정하며 블록의 `mu_visc`는 식에 쓰이지 않는다).
검사는 d_i > 0, d_o > d_i, 0 < θ ≤ π/2, μ_k > 0, μ_s > μ_k, N_min ≥ 0이며 모두 유한해야 한다.

`shift_linkage = :ps` (기본값): 입력 N [N]이 수직력이다. 연결 매개변수 (`back_stop`부터
`initial_position_m`까지)는 저장하지만 쓰지 않고 검사하지 않는다 (Simscape도 PS에서 무시한다).

`shift_linkage = :conserving`: 포트 (B, F, S) (S는 직선 한 포트, 땅 기준)와 상태 x [m] (연결 위치, x′ = v_S),
출력 X = x [m]를 가진다. s = x dir, v_s = v_S dir (dir = +1 `:positive`, −1 `:negative`)일 때

    F_back   = k x + c v_S                  [back_stop이고 s < 0 (엄격)일 때, 그 밖 0]
    F_stroke = k (x − gap dir) + c v_S      [s ≥ gap (포함)일 때, 그 밖 0]
    f_S      = F_back + F_stroke + b_l v_S  [N, S에서 부품으로 흐르는 힘]
    N        = F_stroke dir = k (s − gap) + c v_s  [N]

N은 감쇠 때문에 음수일 수 있고, 그때는 N < N_min이라 마찰이 없다. 매개변수는 `ring_hub_gap_m` = gap [m],
`stop_stiffness_N_m` = k [N/m], `stop_damping_N_s_m` = c [N·s/m], `linkage_viscous_N_s_m` = b_l [N·s/m]이다.
검사는 gap > 0, k > 0, c > 0, b_l ≥ 0, 모두 유한, 처음 풀림이면 x₀ dir ≤ gap, 처음 잠김이면 x₀ dir ≥ gap이다.
접촉 힘은 경계에서 c v_S만큼 뛰므로 연결 모드와 감시 함수로 다룬다. 위치 감시 함수는 반올림 띠
ε = 1e-12 gap [m]을 가진다: 닿음은 띠 밖 (s > gap + ε, s < −ε)에서, 떠남은 반대쪽 띠 밖
(s < gap − ε, s > ε)에서 판정한다. 경계에 붙어 쉰 링의 반올림 위치 (경계 ± 1e-16 m)는 띠 안이라 감시 값이
음수로 남고, 링이 실제로 움직이면 띠를 지날 때 보통의 교차로 잡힌다. 그 때문에 닿음과 떠남 사건은
ε/v (v는 링 속도) 정도 늦게 잡힌다.
"""
struct ConeClutch{L} <: FrictionClutch
    effective_radius_m::Float64
    static_coefficient::Float64
    kinetic_coefficient::Float64
    threshold_force_N::Float64
    initial_locked::Bool
    back_stop::Bool
    ring_hub_gap_m::Float64
    stop_stiffness_N_m::Float64
    stop_damping_N_s_m::Float64
    linkage_viscous_N_s_m::Float64
    direction_sign::Float64
    initial_position_m::Float64

    function ConeClutch(; shift_linkage=:ps, outer_diameter_m=0.15, inner_diameter_m=0.1,
            cone_half_angle_rad=12 * pi / 180, static_coefficient=0.35, kinetic_coefficient=0.3,
            threshold_force_N=1, initial_state=:unlocked, back_stop=true, ring_hub_gap_m=0.003,
            stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3, linkage_viscous_N_s_m=100, direction=:positive,
            initial_position_m=0)
        if shift_linkage !== :ps && shift_linkage !== :conserving
            throw(ArgumentError("shift_linkage must be :ps or :conserving"))
        end
        if direction !== :positive && direction !== :negative
            throw(ArgumentError("direction must be :positive or :negative"))
        end
        validate_clutch_initial_state(initial_state)
        if !isa(back_stop, Bool)
            throw(ArgumentError("back_stop must be true or false"))
        end

        outer = finite_clutch_parameter(outer_diameter_m, :outer_diameter_m)
        inner = finite_clutch_parameter(inner_diameter_m, :inner_diameter_m)
        half_angle = finite_clutch_parameter(cone_half_angle_rad, :cone_half_angle_rad)
        static_mu = finite_clutch_parameter(static_coefficient, :static_coefficient)
        kinetic_mu = finite_clutch_parameter(kinetic_coefficient, :kinetic_coefficient)
        threshold = finite_clutch_parameter(threshold_force_N, :threshold_force_N)
        if inner <= 0
            throw(ArgumentError("inner_diameter_m must be positive"))
        end
        if outer <= inner
            throw(ArgumentError("outer_diameter_m must exceed inner_diameter_m"))
        end
        if half_angle <= 0 || half_angle > pi / 2
            throw(ArgumentError("cone_half_angle_rad must be in (0, pi/2]"))
        end
        if kinetic_mu <= 0
            throw(ArgumentError("kinetic_coefficient must be positive"))
        end
        if static_mu <= kinetic_mu
            throw(ArgumentError("static_coefficient must exceed kinetic_coefficient"))
        end
        if threshold < 0
            throw(ArgumentError("threshold_force_N must be nonnegative"))
        end
        radius = cone_effective_radius(outer, inner, half_angle)

        if direction == :positive
            direction_sign = 1.0
        else
            direction_sign = -1.0
        end
        initial_locked = initial_state == :locked

        if shift_linkage == :conserving
            gap = finite_clutch_parameter(ring_hub_gap_m, :ring_hub_gap_m)
            stiffness = finite_clutch_parameter(stop_stiffness_N_m, :stop_stiffness_N_m)
            damping = finite_clutch_parameter(stop_damping_N_s_m, :stop_damping_N_s_m)
            viscous = finite_clutch_parameter(linkage_viscous_N_s_m, :linkage_viscous_N_s_m)
            initial_position = finite_clutch_parameter(initial_position_m, :initial_position_m)
            if gap <= 0
                throw(ArgumentError("ring_hub_gap_m must be positive"))
            end
            if stiffness <= 0
                throw(ArgumentError("stop_stiffness_N_m must be positive"))
            end
            if damping <= 0
                throw(ArgumentError("stop_damping_N_s_m must be positive"))
            end
            if viscous < 0
                throw(ArgumentError("linkage_viscous_N_s_m must be nonnegative"))
            end
            # 처음 위치 s₀ = x₀ dir은 풀림이면 링 앞 (s₀ ≤ gap), 잠김이면 링 위 (s₀ ≥ gap)여야 한다.
            ring_position = initial_position * direction_sign
            if !initial_locked && ring_position > gap
                throw(ArgumentError("initial position must not pass the ring gap when the clutch starts unlocked"))
            end
            if initial_locked && ring_position < gap
                throw(ArgumentError("initial position must reach the ring gap when the clutch starts locked"))
            end
        else
            # PS는 연결 매개변수를 쓰지 않으므로 검사하지 않고 값만 옮긴다.
            gap = Float64(ring_hub_gap_m)
            stiffness = Float64(stop_stiffness_N_m)
            damping = Float64(stop_damping_N_s_m)
            viscous = Float64(linkage_viscous_N_s_m)
            initial_position = Float64(initial_position_m)
        end
        return new{shift_linkage}(radius, static_mu, kinetic_mu, threshold, initial_locked, back_stop,
            gap, stiffness, damping, viscous, direction_sign, initial_position)
    end
end

clutch_initial_locked(component::ConeClutch) = component.initial_locked

# ---------------------------------------------------------------------------------------------
# PS 연결: 032 Loaded-Contact Rotational Friction과 같다 (입력 N, 점성 0).
# ---------------------------------------------------------------------------------------------

port_domains(::ConeClutch{:ps}) = (MechanicalRotational, MechanicalRotational)
component_inputs(::ConeClutch{:ps}) = 1
has_clutch_threshold(::ConeClutch{:ps}) = true

# 문턱 여유 m = N − N_min [N] (작업 035의 문턱 감시 함수 4).
function clutch_threshold_margin(component::ConeClutch{:ps}, point, view)
    normal_force = input(point, view, 1)
    return normal_force - component.threshold_force_N
end

function torque_limits(component::ConeClutch{:ps}, point, view)
    normal_force = input(point, view, 1)
    if normal_force >= component.threshold_force_N
        scale = (normal_force - component.threshold_force_N) * component.effective_radius_m
    else
        scale = 0.0
    end
    kinetic = component.kinetic_coefficient * scale
    static_limit = component.static_coefficient * scale
    return kinetic, static_limit, -static_limit
end

# ---------------------------------------------------------------------------------------------
# conserving 연결의 모드 묶음: mode = 10 (l + 1) + (c + 1)
# ---------------------------------------------------------------------------------------------

"""
    cone_clutch_mode(clutch_mode, link_mode)

클러치 모드 c ∈ {−1, 0, 1, 2, 3}와 연결 모드 l ∈ {−1, 0, 1, 2}를 회로망 모드 하나로 묶는다.

    mode = 10 (l + 1) + (c + 1)
"""
function cone_clutch_mode(clutch_mode, link_mode)
    return 10 * (link_mode + 1) + (clutch_mode + 1)
end

"""
    clutch_mode_part(mode)

묶인 모드 mode = 10 (l + 1) + (c + 1)에서 클러치 모드 c를 꺼낸다.
"""
clutch_mode_part(mode) = mod(mode, 10) - 1

"""
    link_mode_part(mode)

묶인 모드 mode = 10 (l + 1) + (c + 1)에서 연결 모드 l을 꺼낸다.
"""
link_mode_part(mode) = div(mode, 10) - 1

# ---------------------------------------------------------------------------------------------
# conserving 연결의 힘과 한계
# ---------------------------------------------------------------------------------------------

# 링 접촉의 수직력 N = k (s − gap) + c v_s [N] (s = x dir [m], v_s = v_S dir [m/s]).
function cone_normal_force(component::ConeClutch, point, view)
    ring_position = state(point, view, 1) * component.direction_sign
    ring_velocity = across(point, view, 3) * component.direction_sign
    return component.stop_stiffness_N_m * (ring_position - component.ring_hub_gap_m) +
        component.stop_damping_N_s_m * ring_velocity
end

# 연결 모드 l에서 S가 부품으로 받는 힘 f_S = F_back + F_stroke + b_l v_S [N].
function cone_linkage_force(component::ConeClutch, point, view, link_mode)
    x = state(point, view, 1)
    stop_velocity = across(point, view, 3)
    force = component.linkage_viscous_N_s_m * stop_velocity
    if link_mode == -1
        # 뒤 멈춤: F_back = k x + c v_S.
        force += component.stop_stiffness_N_m * x + component.stop_damping_N_s_m * stop_velocity
    elseif link_mode >= 1
        # 링: F_stroke = k (x − gap dir) + c v_S.
        force += component.stop_stiffness_N_m * (x - component.ring_hub_gap_m * component.direction_sign) +
            component.stop_damping_N_s_m * stop_velocity
    end
    return force
end

# 힘 f_S의 S 속도에 대한 기울기 ∂f_S/∂v_S = b_l (+ c, 접촉일 때) [N·s/m].
function cone_linkage_conductance(component::ConeClutch, link_mode)
    if link_mode == 0
        return component.linkage_viscous_N_s_m
    end
    return component.linkage_viscous_N_s_m + component.stop_damping_N_s_m
end

# 연결 모드 l에서 클러치 한계 (tK, tP, tM) [N·m]. 링 접촉이고 N ≥ N_min인 l = 2만 마찰이 있다.
function cone_torque_limits(component::ConeClutch, point, view, link_mode)
    if link_mode != 2
        return 0.0, 0.0, 0.0
    end
    normal_force = cone_normal_force(component, point, view)
    scale = (normal_force - component.threshold_force_N) * component.effective_radius_m
    kinetic = component.kinetic_coefficient * scale
    static_limit = component.static_coefficient * scale
    return kinetic, static_limit, -static_limit
end

# ---------------------------------------------------------------------------------------------
# conserving 연결의 부품 인터페이스
# ---------------------------------------------------------------------------------------------

port_domains(::ConeClutch{:conserving}) = (MechanicalRotational, MechanicalRotational, MechanicalTranslational)
component_inputs(::ConeClutch{:conserving}) = 0
component_states(::ConeClutch{:conserving}) = 1
component_internals(::ConeClutch{:conserving}) = 1
component_outputs(::ConeClutch{:conserving}) = 1
component_guards(::ConeClutch{:conserving}) = 5
# 감시 함수 1, 2는 연결, 3~5는 클러치 (032의 1~3)다. 모드 정착은 앞 감시 함수부터 모드를 바꾸므로
# 연결을 앞에 두어야 처음 잠김이 한계 0인 임시 연결 모드에서 풀리지 않는다.
guard_directions(::ConeClutch{:conserving}) = (1, 1, 1, 1, 0)
initial_states(component::ConeClutch{:conserving}) = [component.initial_position_m]

function initial_mode(component::ConeClutch{:conserving})
    if component.initial_locked
        clutch_mode = 0
    else
        clutch_mode = CLUTCH_FREE_MODE
    end
    ring_position = component.initial_position_m * component.direction_sign
    if ring_position >= component.ring_hub_gap_m
        link_mode = 1
    elseif component.back_stop && ring_position < 0
        link_mode = -1
    else
        link_mode = 0
    end
    return cone_clutch_mode(clutch_mode, link_mode)
end

# 모드마다 일차인 잔차: B, F는 B → F 흐름 −τ, S는 f_S, 토크 행은 클러치 모드의 식이다.
function evaluate!(residual, jacobian, component::ConeClutch{:conserving}, view, point, mode)
    clutch_mode = clutch_mode_part(mode)
    link_mode = link_mode_part(mode)
    torque = internal(point, view, 1)
    row = view.internals[1]
    add_flow!(residual, view, 1, -torque)
    add_flow!(residual, view, 2, torque)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, -1.0)

    stop_node = port_node(view, 3)
    add_flow!(residual, view, 3, cone_linkage_force(component, point, view, link_mode))
    add_jacobian!(jacobian, stop_node, stop_node, cone_linkage_conductance(component, link_mode))

    if clutch_mode == 0
        # 잠김: e_B − e_F = 0.
        add_equation!(residual, view, 1, across(point, view, 1) - across(point, view, 2))
        stamp_across_difference!(jacobian, view, 1, 1, 2)
        return nothing
    end
    kinetic, _, _ = cone_torque_limits(component, point, view, link_mode)
    # l = 2에서 tK = μ_k r (N − N_min)이 S 속도에 일차로 달린다: ∂tK/∂v_S = μ_k r c dir.
    kinetic_slope = 0.0
    if link_mode == 2
        kinetic_slope = component.kinetic_coefficient * component.effective_radius_m *
            component.stop_damping_N_s_m * component.direction_sign
    end
    if clutch_mode == 1
        target = kinetic
        target_slope = kinetic_slope
    elseif clutch_mode == -1
        target = -kinetic
        target_slope = -kinetic_slope
    elseif clutch_mode == CLUTCH_PROBE_MODE
        target = -1.0
        target_slope = 0.0
    else
        target = 0.0
        target_slope = 0.0
    end
    # 미끄럼, 자유, 시험: τ − target = 0.
    add_equation!(residual, view, 1, torque - target)
    add_jacobian!(jacobian, row, row, 1.0)
    add_jacobian!(jacobian, row, stop_node, -target_slope)
    return nothing
end

# 연결 위치의 미분 x′ = v_S [m/s].
function state_derivatives!(dx, ::ConeClutch{:conserving}, view, point, mode)
    dx[view.states[1]] = across(point, view, 3)
    return nothing
end

# 출력 X = x [m].
function component_outputs!(y, ::ConeClutch{:conserving}, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

# 연결 감시 함수 두 개. s = x dir [m], N = k (s − gap) + c v_s [N].
#
# 위치 감시 함수에는 반올림 띠 ε = 1e-12 gap [m]을 둔다. 링이 위치 경계 (간격 경계 s = gap, 뒤 멈춤 s = 0)에
# 붙어 쉬면 위치가 경계 ± 반올림 (0, ±4e-19, 1e-16 m)이다. 띠가 없으면 그 위치의 감시 값이 0이거나
# 반올림 양·음수라 사건 순간에 두 가지가 틀린다.
#   1. 링이 경계를 떠나는데 감시 값이 0 (또는 반올림 음수)이라 떠남을 놓치고, 옛 접촉 식 k (s − gap)이
#      경계 밖으로 이어져 링을 붙든다.
#   2. 링이 빈 구간인데 감시 값 s − gap이 반올림 양수라 모드 정리가 링 접촉으로 보낸다. 반대로 접촉을
#      거절하면 감시 값이 양수로 남아 나중에 링이 실제로 밀고 들어와도 교차가 없다.
# 그래서 닿음은 띠 밖 (s > gap + ε, s < −ε)에서, 떠남은 반대쪽 띠 밖 (s < gap − ε, s > ε)에서 판정한다.
#   l = 0:  g1 = s − gap − ε,  g2 = −s − ε (back_stop일 때, 아니면 −1)
#   l = −1: g1 = s − ε,        g2 = −1
#   l = 1:  g1 = gap − ε − s,  g2 = N − N_min
#   l = 2:  g1 = gap − ε − s,  g2 = N_min − N
# 경계에 붙어 쉰 링의 반올림 위치는 띠 안이라 위치 감시 값이 모두 음수로 남는다. 링이 실제로 움직이면
# 띠를 지날 때 보통의 교차로 잡힌다. ε을 gap의 1e-12배 (gap 3 mm에서 3e-15 m)로 잡은 이유: 관찰한 가장 큰
# 반올림 잔차는 2.3e-16 m (8e-14 gap)이지만, 띠를 1e-13 gap으로 좁히면 Synchronizer SY4 BDF rtol 1e-6이
# 실패하고 1e-14 gap이면 SY3, DS3이 깨진다 (문제 기록 045 2.1, 2.2). 띠는 위치 정확도의 천장이 된다
# (cone K3, K4 위치 오차 약 3e-14 m). 수직력 감시 함수 (g2, l = 1, 2)는 띠가 없다.
function cone_link_guards(component::ConeClutch, point, view, link_mode)
    ring_position = state(point, view, 1) * component.direction_sign
    gap = component.ring_hub_gap_m
    band = 1e-12 * gap
    if link_mode == 0
        if component.back_stop
            back_guard = -ring_position - band
        else
            back_guard = -1.0
        end
        return ring_position - gap - band, back_guard
    elseif link_mode == -1
        return ring_position - band, -1.0
    end
    normal_force = cone_normal_force(component, point, view)
    if link_mode == 1
        return gap - band - ring_position, normal_force - component.threshold_force_N
    end
    return gap - band - ring_position, component.threshold_force_N - normal_force
end

# 클러치 감시 함수 세 개. 한계는 지금 연결 모드로 계산한다.
# l ≠ 2에서 미끄럼 토크 ±tK = 0이므로 방향이 결과에 영향이 없다.
# 이때 미끄럼 감시를 끄면 반올림 미끄럼의 부호가 풀이 방법마다 다른 사건을 만드는 일을 막는다.
function cone_clutch_guards(component::ConeClutch, point, view, clutch_mode, link_mode)
    if link_mode != 2 && abs(clutch_mode) == 1
        return -1.0, -1.0, -1.0
    end
    if clutch_mode == 1
        return -clutch_slip(component, point, view), -1.0, -1.0
    elseif clutch_mode == -1
        return clutch_slip(component, point, view), -1.0, -1.0
    elseif clutch_mode == 0
        torque = internal(point, view, 1)
        _, upper, lower = cone_torque_limits(component, point, view, link_mode)
        return torque - upper, lower - torque, -1.0
    elseif clutch_mode == CLUTCH_FREE_MODE
        return -1.0, -1.0, 1.0
    end
    return -1.0, -1.0, -1.0
end

function guards!(guard_values, component::ConeClutch{:conserving}, view, point, mode)
    clutch_mode = clutch_mode_part(mode)
    link_mode = link_mode_part(mode)
    link_values = cone_link_guards(component, point, view, link_mode)
    clutch_values = cone_clutch_guards(component, point, view, clutch_mode, link_mode)
    guard_values[view.guards[1]] = link_values[1]
    guard_values[view.guards[2]] = link_values[2]
    guard_values[view.guards[3]] = clutch_values[1]
    guard_values[view.guards[4]] = clutch_values[2]
    guard_values[view.guards[5]] = clutch_values[3]
    return nothing
end

# 연결 감시 함수 guard (1 또는 2)가 0을 지난 뒤의 연결 모드.
function cone_next_link_mode(component::ConeClutch, link_mode, guard, point, view)
    if guard == 1
        if link_mode != 0
            # 뒤에서 떨어짐 (−1), 링에서 떨어짐 (1, 2): 빈 구간으로 간다.
            return 0
        end
        # 링에 닿는 순간의 수직력이 N_min 이상이면 마찰이 있는 2로 들어간다.
        if cone_normal_force(component, point, view) >= component.threshold_force_N
            return 2
        end
        return 1
    end
    if link_mode == 0
        # 뒤 멈춤에 닿음. 위치 감시 함수의 반올림 띠 (cone_link_guards)가 반올림 위치의 진입을 막으므로
        # 여기에 오면 링이 띠를 지나 실제로 뒤 멈춤으로 들어간 것이다.
        return -1
    elseif link_mode == 1
        return 2
    elseif link_mode == 2
        return 1
    end
    return link_mode
end

"""
    next_mode(component::ConeClutch{:conserving}, mode, guard, view, point)

묶인 모드 mode에서 감시 함수 guard가 0을 지난 뒤의 모드를 반환한다. 감시 함수 3~5는 클러치 부분에
032 `next_mode` (감시 함수 번호 − 2)를 쓴다. 감시 함수 1, 2는 연결 모드를 바꾼다.
링에 닿는 순간 (l = 0 → 1 또는 2)은 사건 점의 수직력 N = k (s − gap) + c v_s [N]를 N_min과 비교한다.
마찰이 생기는 전환 (l = 0 또는 1 → 2)에서 클러치 모드가 ±1이면 S = ω_F − ω_B [rad/s]로 다시 정한다.
|S| ≤ 1e-12 max(|ω_B|, |ω_F|, 1)이면 0 (잠김), 그 밖에는 S > 0이면 1, S < 0이면 −1이다.
한계가 0인 동안에는 미끄럼 토크가 0이라 방향을 따라가지 않으므로 옛 방향이 실제 미끄럼과 다를 수 있다.
클러치 미끄럼 감시 함수 (guard = 3)가 양수인데 클러치 모드가 ±1이고 |S|가 반올림 수준
(`clutch_slip_is_rounding`)이면 모드를 그대로 둔다: 반올림 미끄럼은 방향 정보가 없어 뒤집으면
거꾸로 미끄러지고, 실제 0 지남은 `velocity_reset`이 먼저 잠근다 (`next_mode(::FrictionClutch, ...)`와 같다).
"""
function next_mode(component::ConeClutch{:conserving}, mode, guard, view, point)
    clutch_mode = clutch_mode_part(mode)
    link_mode = link_mode_part(mode)
    if guard >= 3
        if guard == 3
            if abs(clutch_mode) == 1
                if clutch_slip_is_rounding(component, point, view)
                    return mode
                end
            end
        end
        new_clutch = next_mode(component, clutch_mode, guard - 2)
        return cone_clutch_mode(new_clutch, link_mode)
    end
    new_link = cone_next_link_mode(component, link_mode, guard, point, view)
    if new_link == 2 && link_mode != 2 && abs(clutch_mode) == 1
        # 마찰이 생기는 사건 점에서 미끄럼이 반올림 수준이면 잠그고, 그 밖에는 방향을 다시 정한다.
        slip = clutch_slip(component, point, view)
        scale = max(abs(across(point, view, 1)), abs(across(point, view, 2)), 1.0)
        if abs(slip) <= 1e-12 * scale
            clutch_mode = 0
        elseif slip > 0
            clutch_mode = 1
        else
            clutch_mode = -1
        end
    end
    return cone_clutch_mode(clutch_mode, new_link)
end

# 032 `settled_mode`의 규칙을 클러치 모드에 쓴다. 자유 모드 (2)만 미끄럼의 부호로 정한다.
function cone_settled_clutch_mode(component::ConeClutch, view, point, clutch_mode)
    if clutch_mode != CLUTCH_FREE_MODE
        return clutch_mode
    end
    slip = clutch_slip(component, point, view)
    # 반올림 수준의 미끄럼은 0으로 본다.
    scale = max(abs(across(point, view, 1)), abs(across(point, view, 2)), 1.0)
    if abs(slip) <= 1e-12 * scale
        return 0
    end
    if slip > 0
        return 1
    end
    return -1
end

function settled_mode(component::ConeClutch{:conserving}, view, point, mode)
    clutch_mode = cone_settled_clutch_mode(component, view, point, clutch_mode_part(mode))
    return cone_clutch_mode(clutch_mode, link_mode_part(mode))
end

# 슬립이 0을 지나면 (감시 함수 3) 잠그고 속도를 맞춘다. 연결 모드는 그대로 둔다.
function velocity_reset(component::ConeClutch{:conserving}, mode, guard, view, point)
    clutch_mode = clutch_mode_part(mode)
    if abs(clutch_mode) == 1 && guard == 3
        return (cone_clutch_mode(0, link_mode_part(mode)), 0.0, nothing)
    end
    return nothing
end

# 되맞춤의 자유·시험 모드는 연결 모드를 잃지 않게 지금 연결 모드와 묶는다.
function reset_free_mode(component::ConeClutch{:conserving}, mode)
    return cone_clutch_mode(CLUTCH_FREE_MODE, link_mode_part(mode))
end

function reset_probe_mode(component::ConeClutch{:conserving}, mode)
    return cone_clutch_mode(CLUTCH_PROBE_MODE, link_mode_part(mode))
end

# 032 `mode_after_reset`의 규칙을 클러치 모드에 쓴다 (한 방향 규칙은 없다).
function cone_clutch_mode_after_reset(old_clutch, torque, kinetic, upper, lower)
    if torque > upper
        return 1
    elseif torque < lower
        return -1
    elseif kinetic <= 0
        return -old_clutch
    end
    return 0
end

function mode_after_reset(component::ConeClutch{:conserving}, old_mode, new_mode, view, point)
    if clutch_mode_part(new_mode) != 0
        return new_mode
    end
    link_mode = link_mode_part(new_mode)
    torque = internal(point, view, 1)
    kinetic, upper, lower = cone_torque_limits(component, point, view, link_mode)
    clutch_mode = cone_clutch_mode_after_reset(clutch_mode_part(old_mode), torque, kinetic, upper, lower)
    return cone_clutch_mode(clutch_mode, link_mode)
end
