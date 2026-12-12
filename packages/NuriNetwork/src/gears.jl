# 기어의 속도 제약, 점성 마찰과 효율 손실을 정의한다.

struct GearLoadEfficiency
    no_load_torque_N_m::Float64
    nominal_output_torque_N_m::Float64
    nominal_efficiency::Float64
    speed_threshold_rad_s::Float64
    load_table_N_m::Vector{Float64}
    efficiency_matrix::Matrix{Float64}
end

"""
    SimpleGear(; ratio=2, output_direction=:opposite, base_viscous_N_m_s_rad=0,
        follower_viscous_N_m_s_rad=0, friction_model=:none, efficiency=0.8,
        power_threshold_W=0.001, temperature_table_K=[280, 300, 320], efficiency_table=[0.95, 0.9, 0.85],
        no_load_torque_N_m=0.1, nominal_output_torque_N_m=5, nominal_efficiency=0.8,
        speed_threshold_rad_s=0.01, load_table_N_m=[1, 5, 10], efficiency_matrix=default_load_efficiency_matrix())

회전 포트 B, F의 각속도 [rad/s]는 `ω_B = s ratio · ω_F`를 만족한다.
`s = −1`이면 `:opposite`(기본값), `s = +1`이면 `:same`이다. 기어비 [무차원]의 기본값은 2다.
유입 토크 [N·m]는 `τ_B = q + μ_B ω_B`, `τ_F = −s ratio · q + μ_F ω_F`다.
점성 마찰 계수 μ_B, μ_F [N·m·s/rad]의 기본값은 각각 0이다.
`:constant`, `:temperature`에서는 `q`를 `t_B`와 `λ`로 나누어 `t_B c(4t_B ω_B/p_th) = λ`를 푼다.
`:load_dependent`의 손실 식은 `t_B − c λ − s τ_i tanh(4ω_F/ω_th) = 0`이다.
여기서 τ_i와 정격 출력 토크는 [N·m], 속도 문턱 ω_th는 [rad/s], 정격 효율은 무차원이다.
`:temperature_load`에서는 τ_i = 0이며 H의 온도 [K]와 부호 있는 t_B [N·m]로 효율 행렬을 보간한다.
두 온도 모델은 `Q = (t_B − λ)ω_B + μ_B ω_B² + μ_F ω_F²` [W]를 H로 내보낸다.
"""
struct SimpleGear <: LossGear
    signed_ratio::Float64
    base_viscous_N_m_s_rad::Float64
    follower_viscous_N_m_s_rad::Float64
    loss::GearLoss
    load_efficiency::GearLoadEfficiency

    function SimpleGear(; ratio=2, output_direction=:opposite,
                        base_viscous_N_m_s_rad=0, follower_viscous_N_m_s_rad=0,
                        friction_model=:none, efficiency=0.8, power_threshold_W=0.001,
                        temperature_table_K=[280, 300, 320], efficiency_table=[0.95, 0.9, 0.85],
                        no_load_torque_N_m=0.1, nominal_output_torque_N_m=5, nominal_efficiency=0.8,
                        speed_threshold_rad_s=0.01, load_table_N_m=[1, 5, 10],
                        efficiency_matrix=default_load_efficiency_matrix())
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
        if is_load_efficiency_model(friction_model)
            loss = gear_loss_for_load_model(friction_model, efficiency, power_threshold_W,
                temperature_table_K, efficiency_table)
        else
            loss = symmetric_gear_loss(friction_model, efficiency, power_threshold_W,
                temperature_table_K, efficiency_table)
        end
        load_efficiency = checked_gear_load_efficiency(friction_model, ratio, no_load_torque_N_m,
            nominal_output_torque_N_m, nominal_efficiency, speed_threshold_rad_s, load_table_N_m,
            efficiency_matrix, length(loss.temperature_table_K))
        return new(signed_ratio, base_viscous_N_m_s_rad, follower_viscous_N_m_s_rad, loss, load_efficiency)
    end
end

port_domains(gear::SimpleGear) = gear_port_domains(gear, (MechanicalRotational, MechanicalRotational))
component_internals(gear::SimpleGear) = is_linear(gear) ? 1 : 2

function Base.:(==)(left::SimpleGear, right::SimpleGear)
    return left.signed_ratio == right.signed_ratio &&
        left.base_viscous_N_m_s_rad == right.base_viscous_N_m_s_rad &&
        left.follower_viscous_N_m_s_rad == right.follower_viscous_N_m_s_rad &&
        left.loss == right.loss && left.load_efficiency == right.load_efficiency
end

"""
    evaluate!(residual, jacobian, gear::SimpleGear, view, point, mode)

`ω_B − s g ω_F = 0`과 맞물림 토크, 점성 흐름을 조립한다. 두 부하 효율 모델의
손실 식은 `t_B − c λ − s τ_i tanh(4ω_F/ω_th) = 0`이며, 온도형은 τ_i = 0이다.
"""
function evaluate!(residual, jacobian, gear::SimpleGear, view, point, mode)
    if is_load_efficiency_model(gear.loss.friction_model)
        return evaluate_gear_load_loss!(residual, jacobian, gear, view, point, mode)
    end
    if !is_linear(gear)
        return evaluate_simple_gear_loss!(residual, jacobian, gear, view, point, mode)
    end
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

function evaluate_simple_gear_loss!(residual, jacobian, gear, view, point, mode)
    base_node = port_node(view, 1)
    follower_node = port_node(view, 2)
    constraint_row = view.internals[1]
    multiplier_column = view.internals[2]
    base_torque_N_m = internal(point, view, 1)
    multiplier = internal(point, view, 2)
    base_speed_rad_s = across(point, view, 1)
    follower_speed_rad_s = across(point, view, 2)
    follower_coefficient = -gear.signed_ratio
    base_viscous = gear.base_viscous_N_m_s_rad
    follower_viscous = gear.follower_viscous_N_m_s_rad

    # B의 맞물림 토크와 F의 이상 전달 토크에 점성 항을 더한다.
    add_flow!(residual, view, 1, base_torque_N_m + base_viscous * base_speed_rad_s)
    add_flow!(residual, view, 2, follower_coefficient * multiplier + follower_viscous * follower_speed_rad_s)
    add_jacobian!(jacobian, base_node, constraint_row, 1.0)
    add_jacobian!(jacobian, follower_node, multiplier_column, follower_coefficient)
    add_jacobian!(jacobian, base_node, base_node, base_viscous)
    add_jacobian!(jacobian, follower_node, follower_node, follower_viscous)

    # 속도 제약과 B의 손실 식을 분리한다.
    add_equation!(residual, view, 1, base_speed_rad_s + follower_coefficient * follower_speed_rad_s)
    add_jacobian!(jacobian, constraint_row, base_node, 1.0)
    add_jacobian!(jacobian, constraint_row, follower_node, follower_coefficient)
    stamp_gear_loss!(residual, jacobian, gear.loss, view, point, mode,
        base_torque_N_m, base_speed_rad_s, 1.0, multiplier, base_node, 0, 3)

    if gear_has_heat(gear)
        viscous_heat_W = base_viscous * base_speed_rad_s^2 + follower_viscous * follower_speed_rad_s^2
        heat_node = stamp_gear_heat!(residual, jacobian, view, 3, base_node, 0,
            base_torque_N_m, 1.0, multiplier, base_speed_rad_s, viscous_heat_W)
        add_jacobian!(jacobian, heat_node, base_node, -2 * base_viscous * base_speed_rad_s)
        add_jacobian!(jacobian, heat_node, follower_node, -2 * follower_viscous * follower_speed_rad_s)
    end
    return nothing
end

"""
    RackAndPinion(; parameterization=:radius, radius_m=0.1, teeth_count=20, tooth_spacing_m=0.005,
        rack_direction=:positive, pinion_viscous_N_m_s_rad=0, rack_viscous_N_s_m=0,
        friction_model=:none, efficiency=0.8, power_threshold_W=0.001,
        temperature_table_K=[280, 300, 320], efficiency_table=[0.95, 0.9, 0.85])

피니언 P의 각속도 [rad/s]와 랙 R의 속도 [m/s] 사이에 `v_R = β r ω_P`를 적용한다.
방향 `:positive`(기본값)는 β = +1, `:negative`는 β = −1이다.
`:radius`(기본값)는 주어진 반지름 [m]을 쓰고, `:tooth`는 `r = n_teeth · x_tooth/(2π)`로 계산한다.
반지름 [m], 이 수 [무차원], 이 간격 [m]의 기본값은 각각 0.1, 20, 0.005다.
유입 토크 [N·m]는 `τ_P = −β r q + μ_P ω_P`, 유입 힘 [N]은 `q_R = q + μ_R v_R`다.
점성 마찰 계수 μ_P [N·m·s/rad]와 μ_R [N·s/m]의 기본값은 각각 0이다.
손실 모델에서는 맞물림 토크 `t_P`와 전달 힘 `λ`에 대해 `t_P c(4t_P ω_P/p_th) = −β r λ`를 푼다.
`:temperature`이면 H의 온도 [K]로 효율을 정하고 `Q = (t_P + β r λ)ω_P + μ_P ω_P² + μ_R v_R²` [W]를 내보낸다.
"""
struct RackAndPinion <: LossGear
    radius_m::Float64
    rack_sign::Float64
    pinion_viscous_N_m_s_rad::Float64
    rack_viscous_N_s_m::Float64
    loss::GearLoss

    function RackAndPinion(; parameterization=:radius, radius_m=0.1, teeth_count=20, tooth_spacing_m=0.005,
                           rack_direction=:positive, pinion_viscous_N_m_s_rad=0, rack_viscous_N_s_m=0,
                           friction_model=:none, efficiency=0.8, power_threshold_W=0.001,
                           temperature_table_K=[280, 300, 320], efficiency_table=[0.95, 0.9, 0.85])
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
        loss = symmetric_gear_loss(friction_model, efficiency, power_threshold_W,
            temperature_table_K, efficiency_table)
        return new(radius_m, rack_sign, pinion_viscous_N_m_s_rad, rack_viscous_N_s_m, loss)
    end
end

port_domains(gear::RackAndPinion) = gear_port_domains(gear, (MechanicalRotational, MechanicalTranslational))
component_internals(gear::RackAndPinion) = is_linear(gear) ? 1 : 2

function Base.:(==)(left::RackAndPinion, right::RackAndPinion)
    return left.radius_m == right.radius_m && left.rack_sign == right.rack_sign &&
        left.pinion_viscous_N_m_s_rad == right.pinion_viscous_N_m_s_rad &&
        left.rack_viscous_N_s_m == right.rack_viscous_N_s_m && left.loss == right.loss
end

function evaluate!(residual, jacobian, gear::RackAndPinion, view, point, mode)
    if !is_linear(gear)
        return evaluate_rack_loss!(residual, jacobian, gear, view, point, mode)
    end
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

function evaluate_rack_loss!(residual, jacobian, gear, view, point, mode)
    pinion_node = port_node(view, 1)
    rack_node = port_node(view, 2)
    constraint_row = view.internals[1]
    multiplier_column = view.internals[2]
    pinion_torque_N_m = internal(point, view, 1)
    rack_force_N = internal(point, view, 2)
    pinion_speed_rad_s = across(point, view, 1)
    rack_speed_m_s = across(point, view, 2)
    pinion_coefficient_m = -gear.rack_sign * gear.radius_m
    pinion_viscous = gear.pinion_viscous_N_m_s_rad
    rack_viscous = gear.rack_viscous_N_s_m

    # P의 토크와 R의 힘에 각 포트의 점성 흐름을 더한다.
    add_flow!(residual, view, 1, pinion_torque_N_m + pinion_viscous * pinion_speed_rad_s)
    add_flow!(residual, view, 2, rack_force_N + rack_viscous * rack_speed_m_s)
    add_jacobian!(jacobian, pinion_node, constraint_row, 1.0)
    add_jacobian!(jacobian, rack_node, multiplier_column, 1.0)
    add_jacobian!(jacobian, pinion_node, pinion_node, pinion_viscous)
    add_jacobian!(jacobian, rack_node, rack_node, rack_viscous)

    # 피니언 반지름으로 원주 속도 제약과 이상 토크를 정한다.
    add_equation!(residual, view, 1, pinion_coefficient_m * pinion_speed_rad_s + rack_speed_m_s)
    add_jacobian!(jacobian, constraint_row, pinion_node, pinion_coefficient_m)
    add_jacobian!(jacobian, constraint_row, rack_node, 1.0)
    stamp_gear_loss!(residual, jacobian, gear.loss, view, point, mode,
        pinion_torque_N_m, pinion_speed_rad_s, pinion_coefficient_m, rack_force_N, pinion_node, 0, 3)

    if gear_has_heat(gear)
        viscous_heat_W = pinion_viscous * pinion_speed_rad_s^2 + rack_viscous * rack_speed_m_s^2
        heat_node = stamp_gear_heat!(residual, jacobian, view, 3, pinion_node, 0,
            pinion_torque_N_m, pinion_coefficient_m, rack_force_N, pinion_speed_rad_s, viscous_heat_W)
        add_jacobian!(jacobian, heat_node, pinion_node, -2 * pinion_viscous * pinion_speed_rad_s)
        add_jacobian!(jacobian, heat_node, rack_node, -2 * rack_viscous * rack_speed_m_s)
    end
    return nothing
end
