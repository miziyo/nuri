# 크랭크의 회전 운동과 슬라이더의 직선 운동을 연결한다.

"""
    SliderCrank(; crank_radius_m=0.1, rod_length_m=0.2, crank_inertia_kg_m2=0.01,
                slider_stiffness_N_m=1e6, slider_damping_N_s_m=1e3,
                initial_angle_rad=π/2, initial_velocity_rad_s=0)

포트 순서는 C(회전), S(직선)이다. 상태 순서는 θ [rad], ω [rad/s],
내부 슬라이더 위치 x_int [m], S 포트 위치 x [m]다. 두 위치의 처음 값은 0이다.
크랭크 반지름 r [m]과 연결봉 길이 L [m]로부터
`ratio(θ) = −r sinθ − r² sinθ cosθ / √(L² − r² sin²θ)` [m/rad]를 구한다.

`ω_C = ω`이고 S 포트의 유입 힘은 `f = −b (ratio ω − v_S) − k (x_int − x)` [N]이다.
미분식은 `θ̇ = ω`, `ω̇ = α`, `ẋ_int = ratio ω`, `ẋ = v_S`다.
크랭크의 각가속도 α [rad/s²]가 내부 대수 미지수이고, C 포트의 유입 토크는 `J α − ratio f` [N·m]다.
J [kg·m²], k [N/m], b [N·s/m]와 r은 양수이고 L > r이어야 한다. 모든 값은 유한해야 한다.
"""
struct SliderCrank <: Component
    crank_radius_m::Float64
    rod_length_m::Float64
    crank_inertia_kg_m2::Float64
    slider_stiffness_N_m::Float64
    slider_damping_N_s_m::Float64
    initial_angle_rad::Float64
    initial_velocity_rad_s::Float64

    function SliderCrank(; crank_radius_m=0.1, rod_length_m=0.2, crank_inertia_kg_m2=0.01,
            slider_stiffness_N_m=1e6, slider_damping_N_s_m=1e3,
            initial_angle_rad=π / 2, initial_velocity_rad_s=0)
        crank_radius_m = mechanism_parameter(crank_radius_m, "crank [m]")
        rod_length_m = mechanism_parameter(rod_length_m, "rod [m]")
        crank_inertia_kg_m2 = mechanism_parameter(crank_inertia_kg_m2, "inertia [kg*m^2]")
        slider_stiffness_N_m = mechanism_parameter(slider_stiffness_N_m, "k [N/m]")
        slider_damping_N_s_m = mechanism_parameter(slider_damping_N_s_m, "b [N*s/m]")
        initial_angle_rad = mechanism_parameter(initial_angle_rad, "theta [rad]")
        initial_velocity_rad_s = mechanism_parameter(initial_velocity_rad_s, "w [rad/s]")
        if crank_radius_m <= 0
            throw(ArgumentError("crank [m] must be positive"))
        end
        if rod_length_m <= crank_radius_m
            throw(ArgumentError("rod [m] must be greater than crank [m]"))
        end
        if crank_inertia_kg_m2 <= 0
            throw(ArgumentError("inertia [kg*m^2] must be positive"))
        end
        if slider_stiffness_N_m <= 0
            throw(ArgumentError("k [N/m] must be positive"))
        end
        if slider_damping_N_s_m <= 0
            throw(ArgumentError("b [N*s/m] must be positive"))
        end
        return new(crank_radius_m, rod_length_m, crank_inertia_kg_m2, slider_stiffness_N_m,
            slider_damping_N_s_m, initial_angle_rad, initial_velocity_rad_s)
    end
end

port_domains(::SliderCrank) = (MechanicalRotational, MechanicalTranslational)
component_states(::SliderCrank) = 4
momentum_states(::SliderCrank) = (2,)
component_internals(::SliderCrank) = 1
has_state_dependent_coefficients(::SliderCrank) = true
# 크랭크 절점의 식에서 v_S의 계수 −ratio(θ) b가 각도에 따라 바뀐다.
is_linear(::SliderCrank) = false
initial_states(crank::SliderCrank) = [crank.initial_angle_rad, crank.initial_velocity_rad_s, 0.0, 0.0]

function slider_crank_ratio(crank::SliderCrank, angle_rad)
    radius_m = crank.crank_radius_m
    rod_m = crank.rod_length_m
    sine = sin(angle_rad)
    projection_m = sqrt(rod_m^2 - radius_m^2 * sine^2)
    return -radius_m * sine - radius_m^2 * sine * cos(angle_rad) / projection_m
end

function slider_crank_force(crank::SliderCrank, view, point, ratio_m_rad)
    angular_velocity_rad_s = state(point, view, 2)
    internal_position_m = state(point, view, 3)
    slider_position_m = state(point, view, 4)
    slider_velocity_m_s = across(point, view, 2)
    velocity_difference_m_s = ratio_m_rad * angular_velocity_rad_s - slider_velocity_m_s
    displacement_difference_m = internal_position_m - slider_position_m
    return -crank.slider_damping_N_s_m * velocity_difference_m_s -
        crank.slider_stiffness_N_m * displacement_difference_m
end

function evaluate!(residual, jacobian, crank::SliderCrank, view, point, mode)
    crank_node = port_node(view, 1)
    slider_node = port_node(view, 2)
    row = view.internals[1]
    angular_acceleration_rad_s2 = internal(point, view, 1)
    ratio_m_rad = slider_crank_ratio(crank, state(point, view, 1))
    force_N = slider_crank_force(crank, view, point, ratio_m_rad)

    # 두 포트의 유입 토크와 힘을 각 절점 보존식에 더한다.
    add_flow!(residual, view, 1, crank.crank_inertia_kg_m2 * angular_acceleration_rad_s2 - ratio_m_rad * force_N)
    add_jacobian!(jacobian, crank_node, row, crank.crank_inertia_kg_m2)
    add_jacobian!(jacobian, crank_node, slider_node, -ratio_m_rad * crank.slider_damping_N_s_m)
    add_flow!(residual, view, 2, force_N)
    add_jacobian!(jacobian, slider_node, slider_node, crank.slider_damping_N_s_m)

    # 크랭크 상태의 각속도는 C 포트의 각속도와 같다.
    add_equation!(residual, view, 1, across(point, view, 1) - state(point, view, 2))
    add_jacobian!(jacobian, row, crank_node, 1.0)
    return nothing
end

function state_derivatives!(dx, crank::SliderCrank, view, point, mode)
    angular_velocity_rad_s = state(point, view, 2)
    ratio_m_rad = slider_crank_ratio(crank, state(point, view, 1))
    dx[view.states[1]] = angular_velocity_rad_s
    dx[view.states[2]] = internal(point, view, 1)
    dx[view.states[3]] = ratio_m_rad * angular_velocity_rad_s
    dx[view.states[4]] = across(point, view, 2)
    return nothing
end
