# 이상 기어의 속도 제약과 포트별 점성 마찰을 정의한다.

"""
    SimpleGear(; ratio=2, output_direction=:opposite, base_viscous_N_m_s_rad=0, follower_viscous_N_m_s_rad=0)

회전 포트 B, F의 각속도 [rad/s]는 `ω_B = s ratio · ω_F`를 만족한다.
`s = −1`이면 `:opposite`(기본값), `s = +1`이면 `:same`이다. 기어비 [무차원]의 기본값은 2다.
유입 토크 [N·m]는 `τ_B = q + μ_B ω_B`, `τ_F = −s ratio · q + μ_F ω_F`다.
점성 마찰 계수 μ_B, μ_F [N·m·s/rad]의 기본값은 각각 0이다.
"""
struct SimpleGear <: Component
    signed_ratio::Float64
    base_viscous_N_m_s_rad::Float64
    follower_viscous_N_m_s_rad::Float64

    function SimpleGear(; ratio=2, output_direction=:opposite,
                        base_viscous_N_m_s_rad=0, follower_viscous_N_m_s_rad=0)
        ratio = mechanism_parameter(ratio, "ratio [1]")
        base_viscous_N_m_s_rad = mechanism_parameter(base_viscous_N_m_s_rad, "mu_visc B [N·m·s/rad]")
        follower_viscous_N_m_s_rad = mechanism_parameter(follower_viscous_N_m_s_rad, "mu_visc F [N·m·s/rad]")
        if ratio <= 0
            throw(ArgumentError("ratio [1] must be positive"))
        end
        if output_direction !== :opposite && output_direction !== :same
            throw(ArgumentError("rotation_direction must be opposite or same"))
        end
        if base_viscous_N_m_s_rad < 0
            throw(ArgumentError("mu_visc B [N·m·s/rad] must be nonnegative"))
        end
        if follower_viscous_N_m_s_rad < 0
            throw(ArgumentError("mu_visc F [N·m·s/rad] must be nonnegative"))
        end
        signed_ratio = output_direction === :opposite ? -ratio : ratio
        return new(signed_ratio, base_viscous_N_m_s_rad, follower_viscous_N_m_s_rad)
    end
end

port_domains(::SimpleGear) = (MechanicalRotational, MechanicalRotational)
component_internals(::SimpleGear) = 1

function evaluate!(residual, jacobian, gear::SimpleGear, view, point, mode)
    base_node = port_node(view, 1)
    follower_node = port_node(view, 2)
    row = view.internals[1]
    q = internal(point, view, 1)
    base_velocity_rad_s = across(point, view, 1)
    follower_velocity_rad_s = across(point, view, 2)

    # 이상 기어의 토크에 각 축에서 기준으로 흐르는 점성 마찰 토크를 더한다.
    add_flow!(residual, view, 1, q + gear.base_viscous_N_m_s_rad * base_velocity_rad_s)
    add_flow!(residual, view, 2, -gear.signed_ratio * q + gear.follower_viscous_N_m_s_rad * follower_velocity_rad_s)
    add_jacobian!(jacobian, base_node, row, 1.0)
    add_jacobian!(jacobian, follower_node, row, -gear.signed_ratio)
    add_jacobian!(jacobian, base_node, base_node, gear.base_viscous_N_m_s_rad)
    add_jacobian!(jacobian, follower_node, follower_node, gear.follower_viscous_N_m_s_rad)

    add_equation!(residual, view, 1, base_velocity_rad_s - gear.signed_ratio * follower_velocity_rad_s)
    add_jacobian!(jacobian, row, base_node, 1.0)
    add_jacobian!(jacobian, row, follower_node, -gear.signed_ratio)
    return nothing
end

"""
    RackAndPinion(; parameterization=:radius, radius_m=0.1, teeth_count=20, tooth_spacing_m=0.005,
                  rack_direction=:positive, pinion_viscous_N_m_s_rad=0, rack_viscous_N_s_m=0)

피니언 P의 각속도 [rad/s]와 랙 R의 속도 [m/s] 사이에 `v_R = β r ω_P`를 적용한다.
방향 `:positive`(기본값)는 β = +1, `:negative`는 β = −1이다.
`:radius`(기본값)는 주어진 반지름 [m]을 쓰고, `:tooth`는 `r = n_teeth · x_tooth/(2π)`로 계산한다.
반지름 [m], 이 수 [무차원], 이 간격 [m]의 기본값은 각각 0.1, 20, 0.005다.
유입 토크 [N·m]는 `τ_P = −β r q + μ_P ω_P`, 유입 힘 [N]은 `q_R = q + μ_R v_R`다.
점성 마찰 계수 μ_P [N·m·s/rad]와 μ_R [N·s/m]의 기본값은 각각 0이다.
"""
struct RackAndPinion <: Component
    radius_m::Float64
    rack_sign::Float64
    pinion_viscous_N_m_s_rad::Float64
    rack_viscous_N_s_m::Float64

    function RackAndPinion(; parameterization=:radius, radius_m=0.1, teeth_count=20, tooth_spacing_m=0.005,
                           rack_direction=:positive, pinion_viscous_N_m_s_rad=0, rack_viscous_N_s_m=0)
        if parameterization !== :radius && parameterization !== :tooth
            throw(ArgumentError("param must be radius or tooth"))
        end
        if rack_direction !== :positive && rack_direction !== :negative
            throw(ArgumentError("rack_direction_sign must be positive or negative"))
        end
        radius_m = mechanism_parameter(radius_m, "radius [m]")
        teeth_count = mechanism_parameter(teeth_count, "n_teeth [1]")
        tooth_spacing_m = mechanism_parameter(tooth_spacing_m, "x_tooth [m]")
        pinion_viscous_N_m_s_rad = mechanism_parameter(pinion_viscous_N_m_s_rad, "mu_visc_P [N·m·s/rad]")
        rack_viscous_N_s_m = mechanism_parameter(rack_viscous_N_s_m, "mu_visc_R [N·s/m]")
        if radius_m <= 0
            throw(ArgumentError("radius [m] must be positive"))
        end
        if teeth_count <= 0
            throw(ArgumentError("n_teeth [1] must be positive"))
        end
        if tooth_spacing_m <= 0
            throw(ArgumentError("x_tooth [m] must be positive"))
        end
        if pinion_viscous_N_m_s_rad < 0
            throw(ArgumentError("mu_visc_P [N·m·s/rad] must be nonnegative"))
        end
        if rack_viscous_N_s_m < 0
            throw(ArgumentError("mu_visc_R [N·s/m] must be nonnegative"))
        end

        if parameterization === :tooth
            circumference_m = teeth_count * tooth_spacing_m
            radius_m = circumference_m / (2π)
            if isinf(circumference_m)
                radius_m = (teeth_count / (2π)) * tooth_spacing_m
            end
            if !isfinite(radius_m) || radius_m <= 0
                throw(ArgumentError("radius [m] from n_teeth and x_tooth must be finite and positive"))
            end
        end
        rack_sign = rack_direction === :positive ? 1.0 : -1.0
        return new(radius_m, rack_sign, pinion_viscous_N_m_s_rad, rack_viscous_N_s_m)
    end
end

port_domains(::RackAndPinion) = (MechanicalRotational, MechanicalTranslational)
component_internals(::RackAndPinion) = 1

function evaluate!(residual, jacobian, gear::RackAndPinion, view, point, mode)
    pinion_node = port_node(view, 1)
    rack_node = port_node(view, 2)
    row = view.internals[1]
    q = internal(point, view, 1)
    signed_radius_m = gear.rack_sign * gear.radius_m
    pinion_velocity_rad_s = across(point, view, 1)
    rack_velocity_m_s = across(point, view, 2)

    # 내부 미지수 q가 전달하는 힘과 각 포트의 점성 마찰을 합친다.
    add_flow!(residual, view, 1, -signed_radius_m * q + gear.pinion_viscous_N_m_s_rad * pinion_velocity_rad_s)
    add_flow!(residual, view, 2, q + gear.rack_viscous_N_s_m * rack_velocity_m_s)
    add_jacobian!(jacobian, pinion_node, row, -signed_radius_m)
    add_jacobian!(jacobian, rack_node, row, 1.0)
    add_jacobian!(jacobian, pinion_node, pinion_node, gear.pinion_viscous_N_m_s_rad)
    add_jacobian!(jacobian, rack_node, rack_node, gear.rack_viscous_N_s_m)

    add_equation!(residual, view, 1, rack_velocity_m_s - signed_radius_m * pinion_velocity_rad_s)
    add_jacobian!(jacobian, row, rack_node, 1.0)
    add_jacobian!(jacobian, row, pinion_node, -signed_radius_m)
    return nothing
end
