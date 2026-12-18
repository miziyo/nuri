# Driveline의 장력만 전하는 케이블과 강체 로프 드럼을 조립한다.
#
# 케이블 늘어남 x > 0 (팽팽)에서 장력 T = max(0, k x + c ẋ), x ≤ 0 (느슨)에서 T = 0이다.
# 감시 함수 g = x의 양쪽 교차로 팽팽 (모드 1)과 느슨 (모드 0)을 바꾼다.
# 팽팽한 동안 k x + c ẋ < 0이면 장력을 0으로 자른다 (밀지 않는다).

"""
    cable_tension(stiffness, damping, elongation, elongation_rate, taut)

케이블 장력 T [N]와 ∂T/∂ẋ를 반환한다. 느슨하거나 k x + c ẋ ≤ 0이면 (0, 0)이다.
"""
@inline function cable_tension(stiffness, damping, elongation, elongation_rate, taut)
    if !taut
        return 0.0, 0.0
    end
    tension = stiffness * elongation + damping * elongation_rate
    if tension <= 0
        return 0.0, 0.0
    end
    return tension, damping
end

"""
    Cable(; stiffness_N_m=1e5, damping_N_s_m=100, initial_elongation_m=0)

Simscape Driveline Cable. 포트는 (R, C)이고 늘어남 x [m]는 dx/dt = v_R − v_C다.
장력 T = max(0, k x + c ẋ) (x > 0), T = 0 (x ≤ 0) [N]이 R에서 C로 흐른다 (q_R = T, q_C = −T).
처음 늘어남이 음수이면 그만큼 느슨하다.
"""
struct Cable <: Component
    stiffness_N_m::Float64
    damping_N_s_m::Float64
    initial_elongation_m::Float64

    function Cable(; stiffness_N_m=1e5, damping_N_s_m=100, initial_elongation_m=0)
        stiffness_N_m = finite_mechanical_parameter(stiffness_N_m, :stiffness_N_m)
        if stiffness_N_m <= 0
            throw(ArgumentError("stiffness_N_m must be positive"))
        end
        damping_N_s_m = finite_mechanical_parameter(damping_N_s_m, :damping_N_s_m)
        if damping_N_s_m < 0
            throw(ArgumentError("damping_N_s_m must be nonnegative"))
        end
        initial_elongation_m = finite_mechanical_parameter(initial_elongation_m, :initial_elongation_m)
        return new(stiffness_N_m, damping_N_s_m, initial_elongation_m)
    end
end

port_domains(::Cable) = (MechanicalTranslational, MechanicalTranslational)
component_states(::Cable) = 1
component_guards(::Cable) = 1
guard_directions(::Cable) = (0,)
is_linear(::Cable) = false
initial_states(component::Cable) = [component.initial_elongation_m]
initial_mode(component::Cable) = component.initial_elongation_m > 0 ? 1 : 0
next_mode(::Cable, mode, guard) = 1 - mode
settled_mode(::Cable, view, point, mode) = state(point, view, 1) > 0 ? 1 : 0

@inline function guards!(values, ::Cable, view, point, mode)
    values[view.guards[1]] = state(point, view, 1)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::Cable, view, point, mode)
    tension_N, slope = cable_tension(component.stiffness_N_m, component.damping_N_s_m,
        state(point, view, 1), across_difference(point, view), mode == 1)
    # T = s ẋ + (T − s ẋ). 위치량 편미분은 s = ∂T/∂ẋ다.
    offset_N = tension_N - slope * across_difference(point, view)
    return evaluate_dissipator!(residual, jacobian, view, point, slope, offset_N)
end

@inline function state_derivatives!(dx, ::Cable, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end

"""
    RopeDrumConstraint(; radius_m=0.1, windup=:opposite, damping_N_m_s_rad=1e-3)

Rope Drum의 강체 구속 부분이다. 포트는 (S 회전축, A 로프 끝, B 로프 끝)이다. s = +1 (`:opposite`) 또는
s = −1 (`:same`)이다. 내부 미지수는 두 로프 힘 λ_A, λ_B [N]다.

    v_A = r ω_S,  v_B = −s v_A
    q_A = λ_A,  q_B = λ_B,  q_S = b ω_S − r λ_A + s r λ_B

일률 q_S ω_S + q_A v_A + q_B v_B = b ω_S²이다 (이상 전달은 손실이 없다).
"""
struct RopeDrumConstraint <: Component
    radius_m::Float64
    windup_sign::Float64
    damping_N_m_s_rad::Float64
end

port_domains(::RopeDrumConstraint) = (MechanicalRotational, MechanicalTranslational, MechanicalTranslational)
component_internals(::RopeDrumConstraint) = 2

@inline function evaluate!(residual, jacobian, component::RopeDrumConstraint, view, point, mode)
    radius_m = component.radius_m
    windup_sign = component.windup_sign
    damping = component.damping_N_m_s_rad
    shaft_node = port_node(view, 1)
    node_a = port_node(view, 2)
    node_b = port_node(view, 3)
    row_a = view.internals[1]
    row_b = view.internals[2]
    force_a = internal(point, view, 1)
    force_b = internal(point, view, 2)
    shaft_rad_s = across(point, view, 1)
    add_flow!(residual, view, 1, damping * shaft_rad_s - radius_m * force_a + windup_sign * radius_m * force_b)
    add_flow!(residual, view, 2, force_a)
    add_flow!(residual, view, 3, force_b)
    add_jacobian!(jacobian, shaft_node, shaft_node, damping)
    add_jacobian!(jacobian, shaft_node, row_a, -radius_m)
    add_jacobian!(jacobian, shaft_node, row_b, windup_sign * radius_m)
    add_jacobian!(jacobian, node_a, row_a, 1.0)
    add_jacobian!(jacobian, node_b, row_b, 1.0)
    # v_A − r ω = 0, v_B + s r ω = 0.
    add_equation!(residual, view, 1, across(point, view, 2) - radius_m * shaft_rad_s)
    add_jacobian!(jacobian, row_a, node_a, 1.0)
    add_jacobian!(jacobian, row_a, shaft_node, -radius_m)
    add_equation!(residual, view, 2, across(point, view, 3) + windup_sign * radius_m * shaft_rad_s)
    add_jacobian!(jacobian, row_b, node_b, 1.0)
    add_jacobian!(jacobian, row_b, shaft_node, windup_sign * radius_m)
    return nothing
end

"""
    RopeDrum(; radius_m=0.1, windup=:opposite, damping_N_m_s_rad=1e-3, inertia=false, inertia_kg_m2=0.01,
             initial_velocity_rad_s=0)

Simscape Driveline Rope Drum. 포트는 (S 회전축, A 로프 끝, B 로프 끝)이다. 로프는 늘어나지 않는다
(`.ssc`와 같다). `windup=:opposite` (s = +1)이면 A와 B가 반대로 감긴다.

    v_A = r ω_S,  v_B = −s v_A,  τ_S = b ω_S − r (f_A − s f_B)

`inertia=true`이면 S에 드럼 관성 J (처음 각속도 ω₀)를 더한다. r > 0, b ≥ 0, J > 0이다.
"""
struct RopeDrum <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}

    function RopeDrum(; radius_m=0.1, windup=:opposite, damping_N_m_s_rad=1e-3, inertia=false,
                      inertia_kg_m2=0.01, initial_velocity_rad_s=0)
        radius_m = checked_positive_parameter(radius_m, :radius_m)
        if windup !== :opposite && windup !== :same
            throw(ArgumentError("windup must be :opposite or :same"))
        end
        damping = checked_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad)
        windup_sign = windup === :opposite ? 1.0 : -1.0
        parts = Tuple{String, Component, Tuple}[
            ("drum", RopeDrumConstraint(radius_m, windup_sign, damping), (1, 2, 3))]
        if inertia
            push!(parts, ("inertia", Inertia(; inertia_kg_m2=inertia_kg_m2,
                initial_velocity_rad_s=initial_velocity_rad_s), (1,)))
        end
        return new(parts)
    end
end

composite_parts(drum::RopeDrum) = drum.parts
composite_port_domains(::RopeDrum) = (MechanicalRotational, MechanicalTranslational, MechanicalTranslational)
