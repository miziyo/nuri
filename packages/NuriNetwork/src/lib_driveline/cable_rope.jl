# Driveline의 장력만 전하는 케이블과 로프 드럼을 조립한다.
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
    RopeDrum(; radius_m=0.1, stiffness_N_m=1e5, damping_N_s_m=100, initial_elongation_A_m=0,
             initial_elongation_B_m=0)

Simscape Driveline Rope Drum. 포트는 (S 회전축, A 로프 끝, B 로프 끝)이다. 드럼 반지름 r [m]에
로프 A와 B가 반대 방향으로 감긴다. A, B의 속도는 드럼에서 멀어지는 쪽이 양수다.

    dx_A/dt = v_A + r ω_S,  dx_B/dt = v_B − r ω_S
    q_A = T_A,  q_B = T_B,  q_S = r (T_A − T_B)

장력 T는 `Cable`과 같은 장력만 전하는 식이다. 감시 함수 g₁ = x_A, g₂ = x_B로 두 로프의 팽팽함을 따로 바꾼다.
모드는 m = (A 팽팽) + 2 (B 팽팽)이다.
"""
struct RopeDrum <: Component
    radius_m::Float64
    stiffness_N_m::Float64
    damping_N_s_m::Float64
    initial_elongation_A_m::Float64
    initial_elongation_B_m::Float64

    function RopeDrum(; radius_m=0.1, stiffness_N_m=1e5, damping_N_s_m=100, initial_elongation_A_m=0,
                      initial_elongation_B_m=0)
        radius_m = finite_mechanical_parameter(radius_m, :radius_m)
        if radius_m <= 0
            throw(ArgumentError("radius_m must be positive"))
        end
        cable = Cable(; stiffness_N_m=stiffness_N_m, damping_N_s_m=damping_N_s_m)
        initial_elongation_A_m = finite_mechanical_parameter(initial_elongation_A_m, :initial_elongation_A_m)
        initial_elongation_B_m = finite_mechanical_parameter(initial_elongation_B_m, :initial_elongation_B_m)
        return new(radius_m, cable.stiffness_N_m, cable.damping_N_s_m, initial_elongation_A_m, initial_elongation_B_m)
    end
end

port_domains(::RopeDrum) = (MechanicalRotational, MechanicalTranslational, MechanicalTranslational)
component_states(::RopeDrum) = 2
component_guards(::RopeDrum) = 2
guard_directions(::RopeDrum) = (0, 0)
is_linear(::RopeDrum) = false
initial_states(component::RopeDrum) = [component.initial_elongation_A_m, component.initial_elongation_B_m]

# 두 로프의 팽팽함을 모드 하나로 묶는다: m = a + 2 b.
rope_drum_mode(taut_a, taut_b) = (taut_a ? 1 : 0) + (taut_b ? 2 : 0)

function initial_mode(component::RopeDrum)
    return rope_drum_mode(component.initial_elongation_A_m > 0, component.initial_elongation_B_m > 0)
end

function next_mode(::RopeDrum, mode, guard)
    # 감시 함수 k의 비트를 뒤집는다.
    if guard == 1
        return xor(mode, 1)
    end
    return xor(mode, 2)
end

function settled_mode(::RopeDrum, view, point, mode)
    return rope_drum_mode(state(point, view, 1) > 0, state(point, view, 2) > 0)
end

@inline function guards!(values, ::RopeDrum, view, point, mode)
    values[view.guards[1]] = state(point, view, 1)
    values[view.guards[2]] = state(point, view, 2)
    return nothing
end

# 로프 늘어남 속도 (ẋ_A, ẋ_B).
@inline function rope_rates(component::RopeDrum, view, point)
    surface_m_s = component.radius_m * across(point, view, 1)
    return across(point, view, 2) + surface_m_s, across(point, view, 3) - surface_m_s
end

@inline function evaluate!(residual, jacobian, component::RopeDrum, view, point, mode)
    radius_m = component.radius_m
    rate_a, rate_b = rope_rates(component, view, point)
    tension_a, slope_a = cable_tension(component.stiffness_N_m, component.damping_N_s_m,
        state(point, view, 1), rate_a, (mode & 1) == 1)
    tension_b, slope_b = cable_tension(component.stiffness_N_m, component.damping_N_s_m,
        state(point, view, 2), rate_b, (mode & 2) == 2)
    add_flow!(residual, view, 1, radius_m * (tension_a - tension_b))
    add_flow!(residual, view, 2, tension_a)
    add_flow!(residual, view, 3, tension_b)
    shaft_node = port_node(view, 1)
    node_a = port_node(view, 2)
    node_b = port_node(view, 3)
    # ∂T_A/∂ω_S = s_A r, ∂T_A/∂v_A = s_A. ∂T_B/∂ω_S = −s_B r, ∂T_B/∂v_B = s_B.
    add_jacobian!(jacobian, shaft_node, shaft_node, radius_m^2 * (slope_a + slope_b))
    add_jacobian!(jacobian, shaft_node, node_a, radius_m * slope_a)
    add_jacobian!(jacobian, shaft_node, node_b, -radius_m * slope_b)
    add_jacobian!(jacobian, node_a, shaft_node, slope_a * radius_m)
    add_jacobian!(jacobian, node_a, node_a, slope_a)
    add_jacobian!(jacobian, node_b, shaft_node, -slope_b * radius_m)
    add_jacobian!(jacobian, node_b, node_b, slope_b)
    return nothing
end

@inline function state_derivatives!(dx, component::RopeDrum, view, point, mode)
    rate_a, rate_b = rope_rates(component, view, point)
    dx[view.states[1]] = rate_a
    dx[view.states[2]] = rate_b
    return nothing
end
