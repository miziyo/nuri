# 각도 기반 회전 축과 위치 기반 병진 포트를 잇는 바퀴와 축 기구를 정의한다.

"""
    WheelAndAxleABPB(; radius_m=0.05, orientation=:positive)

포트 순서는 Br, Fr (각도 기반 회전), Rt (위치 기반 병진)이다.
Br과 Fr은 같은 축이다: ω_Br = ω_Fr [rad/s]이고 시작 각 차이는 θ_Fr − θ_Br = 0 [rad]이다.
축의 각속도와 Rt의 절대 속도 v [m/s] 사이에 `v = o R ω_Br`를 둔다.
Rt에서 기구로 들어가는 힘 q [N]는 Br에 토크 `τ = −o R q` [N·m]로 들어간다. 그래서 `τ ω + q v = 0`이다.
Br에서 Fr로 전달되는 토크는 망에서 구한다.

반지름 R [m]은 양수다. 방향 `:positive`(기본값)는 o = +1, `:negative`는 o = −1이다.
위치 관계는 두지 않는다. Rt의 시작 위치는 다른 부품의 연결로 정한다.
"""
struct WheelAndAxleABPB <: Component
    signed_radius_m::Float64

    function WheelAndAxleABPB(; radius_m=0.05, orientation=:positive)
        radius_m = pb_parameter(radius_m, :radius_m)
        if radius_m <= 0
            throw(ArgumentError("radius_m must be positive"))
        end
        if orientation !== :positive && orientation !== :negative
            throw(ArgumentError("orientation must be :positive or :negative"))
        end
        if orientation === :positive
            return new(radius_m)
        end
        return new(-radius_m)
    end
end

port_domains(::WheelAndAxleABPB) = (MechanicalRotationalAB, MechanicalRotationalAB, MechanicalTranslationalPB)
component_internals(::WheelAndAxleABPB) = 2
initial_displacement_links(::WheelAndAxleABPB) = ((1, 2, 0.0),)

@inline function evaluate!(residual, jacobian, wheel::WheelAndAxleABPB, view, point, mode)
    base_axle_node = port_node(view, 1)
    follower_axle_node = port_node(view, 2)
    translational_node = port_node(view, 3)
    force_row = view.internals[1]
    link_row = view.internals[2]
    signed_radius_m = wheel.signed_radius_m

    # Rt에서 들어가는 힘 q를 부호 있는 반지름으로 Br의 토크 −o R q로 바꾼다.
    force_N = internal(point, view, 1)
    add_flow!(residual, view, 3, force_N)
    add_jacobian!(jacobian, translational_node, force_row, 1.0)
    add_flow!(residual, view, 1, -signed_radius_m * force_N)
    add_jacobian!(jacobian, base_axle_node, force_row, -signed_radius_m)

    # 축의 연결 토크는 Br에서 나가 Fr로 들어간다.
    link_torque_N_m = internal(point, view, 2)
    add_flow!(residual, view, 1, link_torque_N_m)
    add_jacobian!(jacobian, base_axle_node, link_row, 1.0)
    add_flow!(residual, view, 2, -link_torque_N_m)
    add_jacobian!(jacobian, follower_axle_node, link_row, -1.0)

    # 식 1: v_Rt − o R ω_Br = 0.
    axle_velocity_rad_s = across(point, view, 1)
    translational_velocity_m_s = across(point, view, 3)
    add_equation!(residual, view, 1, translational_velocity_m_s - signed_radius_m * axle_velocity_rad_s)
    add_jacobian!(jacobian, force_row, translational_node, 1.0)
    add_jacobian!(jacobian, force_row, base_axle_node, -signed_radius_m)

    # 식 2: ω_Br − ω_Fr = 0.
    add_equation!(residual, view, 2, axle_velocity_rad_s - across(point, view, 2))
    add_jacobian!(jacobian, link_row, base_axle_node, 1.0)
    add_jacobian!(jacobian, link_row, follower_axle_node, -1.0)
    return nothing
end
