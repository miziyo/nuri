# 기어 상자, 지렛대, 바퀴-축의 속도 제약과 흐름량을 정의한다.

function mechanism_parameter(value, label)
    if !isa(value, Real)
        throw(ArgumentError("$label must be a real number"))
    end
    return finite_mechanical_parameter(value, label)
end

"""
    GearBox(; ratio=5)

회전 포트 S, O의 각속도 [rad/s]와 유입 토크 [N·m]를
`ω_S = ratio · ω_O`, `τ_O = −ratio · τ_S`로 묶는다.
기어비 [무차원]의 기본값은 5이며, 유한한 0 아닌 값이어야 한다.
"""
struct GearBox <: Component
    ratio::Float64

    function GearBox(; ratio=5)
        ratio = mechanism_parameter(ratio, "ratio [1]")
        if ratio == 0
            throw(ArgumentError("ratio [1] must be nonzero"))
        end
        return new(ratio)
    end
end

port_domains(::GearBox) = (MechanicalRotational, MechanicalRotational)
component_internals(::GearBox) = 1

function evaluate!(residual, jacobian, gear::GearBox, view, point, mode)
    source_node = port_node(view, 1)
    output_node = port_node(view, 2)
    row = view.internals[1]
    q = internal(point, view, 1)

    # 내부 미지수는 S 포트의 유입 토크다.
    add_flow!(residual, view, 1, q)
    add_flow!(residual, view, 2, -gear.ratio * q)
    add_jacobian!(jacobian, source_node, row, 1.0)
    add_jacobian!(jacobian, output_node, row, -gear.ratio)

    source_velocity_rad_s = across(point, view, 1)
    output_velocity_rad_s = across(point, view, 2)
    add_equation!(residual, view, 1, source_velocity_rad_s - gear.ratio * output_velocity_rad_s)
    add_jacobian!(jacobian, row, source_node, 1.0)
    add_jacobian!(jacobian, row, output_node, -gear.ratio)
    return nothing
end

"""
    Lever(; arm_AC_m=0.1, arm_BC_m=0.1)

직선 포트 A, B, C에서 속도 [m/s]는 `v_C = a v_A + b v_B`를 만족한다.
유입 힘 [N]은 `q_A = −a q_C`, `q_B = −b q_C`다.
`a = arm_BC/(arm_AC + arm_BC)`, `b = arm_AC/(arm_AC + arm_BC)`이며
두 팔 길이 [m]의 기본값은 각각 0.1이다.
"""
struct Lever <: Component
    a::Float64
    b::Float64

    function Lever(; arm_AC_m=0.1, arm_BC_m=0.1)
        arm_AC_m = mechanism_parameter(arm_AC_m, "arm_AC [m]")
        arm_BC_m = mechanism_parameter(arm_BC_m, "arm_BC [m]")
        if arm_AC_m <= 0
            throw(ArgumentError("arm_AC [m] must be positive"))
        end
        if arm_BC_m <= 0
            throw(ArgumentError("arm_BC [m] must be positive"))
        end

        total_m = arm_AC_m + arm_BC_m
        if isinf(total_m)
            # 같은 비율로 줄여 팔 길이 합의 오버플로를 피한다.
            arm_AC_m /= 2
            arm_BC_m /= 2
            total_m = arm_AC_m + arm_BC_m
        end
        return new(arm_BC_m / total_m, arm_AC_m / total_m)
    end
end

port_domains(::Lever) = (MechanicalTranslational, MechanicalTranslational, MechanicalTranslational)
component_internals(::Lever) = 1

function evaluate!(residual, jacobian, lever::Lever, view, point, mode)
    node_A = port_node(view, 1)
    node_B = port_node(view, 2)
    node_C = port_node(view, 3)
    row = view.internals[1]
    q = internal(point, view, 1)

    # C 포트의 유입 힘을 두 팔 길이의 비로 A와 B에 전달한다.
    add_flow!(residual, view, 1, -lever.a * q)
    add_flow!(residual, view, 2, -lever.b * q)
    add_flow!(residual, view, 3, q)
    add_jacobian!(jacobian, node_A, row, -lever.a)
    add_jacobian!(jacobian, node_B, row, -lever.b)
    add_jacobian!(jacobian, node_C, row, 1.0)

    velocity_A_m_s = across(point, view, 1)
    velocity_B_m_s = across(point, view, 2)
    velocity_C_m_s = across(point, view, 3)
    add_equation!(residual, view, 1, velocity_C_m_s - lever.a * velocity_A_m_s - lever.b * velocity_B_m_s)
    add_jacobian!(jacobian, row, node_C, 1.0)
    add_jacobian!(jacobian, row, node_A, -lever.a)
    add_jacobian!(jacobian, row, node_B, -lever.b)
    return nothing
end

"""
    WheelAndAxle(; radius_m=0.05, orientation=:positive)

회전 포트 A의 각속도 [rad/s]와 직선 포트 P의 속도 [m/s] 사이에
`v_P = o R ω_A`를 적용한다. 유입 토크 [N·m]와 힘 [N]은 `τ_A = −o R q_P`로 연결된다.
반지름 R [m]의 기본값은 0.05다. 방향 `:positive`(기본값)는 o = +1,
`:negative`는 o = −1이다.
"""
struct WheelAndAxle <: Component
    signed_radius_m::Float64

    function WheelAndAxle(; radius_m=0.05, orientation=:positive)
        radius_m = mechanism_parameter(radius_m, "R [m]")
        if radius_m <= 0
            throw(ArgumentError("R [m] must be positive"))
        end
        if orientation !== :positive && orientation !== :negative
            throw(ArgumentError("or must be positive or negative"))
        end
        return new(orientation === :positive ? radius_m : -radius_m)
    end
end

port_domains(::WheelAndAxle) = (MechanicalRotational, MechanicalTranslational)
component_internals(::WheelAndAxle) = 1

function evaluate!(residual, jacobian, wheel::WheelAndAxle, view, point, mode)
    axle_node = port_node(view, 1)
    wheel_node = port_node(view, 2)
    row = view.internals[1]
    q = internal(point, view, 1)

    # 내부 미지수인 P 포트의 유입 힘에 부호 있는 반지름을 곱해 토크로 바꾼다.
    add_flow!(residual, view, 1, -wheel.signed_radius_m * q)
    add_flow!(residual, view, 2, q)
    add_jacobian!(jacobian, axle_node, row, -wheel.signed_radius_m)
    add_jacobian!(jacobian, wheel_node, row, 1.0)

    axle_velocity_rad_s = across(point, view, 1)
    wheel_velocity_m_s = across(point, view, 2)
    add_equation!(residual, view, 1, wheel_velocity_m_s - wheel.signed_radius_m * axle_velocity_rad_s)
    add_jacobian!(jacobian, row, wheel_node, 1.0)
    add_jacobian!(jacobian, row, axle_node, -wheel.signed_radius_m)
    return nothing
end
