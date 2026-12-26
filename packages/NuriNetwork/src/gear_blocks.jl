# 기어별 속도 제약과 포트의 맞물림 토크, 힘, 열을 조립한다.

function worm_ratio(value)
    ratio = mechanism_parameter(value, "ratio [1]")
    if ratio < 1
        throw(ArgumentError("ratio [1] must be at least 1"))
    end
    return ratio
end

"""
    WormGear(; ratio=25, thread_direction=:right, friction_model=:none, parameterization=:geometry, ...)

포트 (W, G)의 각속도 [rad/s]에 `ω_W − σ R ω_G = 0`을 적용한다.
오른나사는 σ = +1, 왼나사는 σ = −1이다. G의 맞물림 토크 [N·m]는
`t_G c(4t_G ω_G/p_th) = −σ R λ`를 만족하며, W의 맞물림 토크는 λ다.
점성 토크는 각 축에 `μω`로 더한다. `:temperature`이면 H로
`Q = (t_G + σ R λ)ω_G + μ_W ω_W² + μ_G ω_G²` [W]를 내보낸다.
"""
struct WormGear <: LossGear
    gear_coefficient::Float64
    worm_viscous_N_m_s_rad::Float64
    gear_viscous_N_m_s_rad::Float64
    loss::GearLoss

    function WormGear(; ratio=25, thread_direction=:right, friction_model=:none, parameterization=:geometry,
            pressure_angle_deg=17.5, lead_angle_deg=20, friction_coefficient=0.08,
            efficiency_wg=0.74, efficiency_gw=0.65, power_threshold_W=0.001,
            temperature_table_K=[280, 300, 320], efficiency_wg_table=[0.75, 0.65, 0.6],
            efficiency_gw_table=[0.5, 0.45, 0.4], worm_viscous_N_m_s_rad=0, gear_viscous_N_m_s_rad=0)
        coefficient = -gear_thread_sign(thread_direction) * worm_ratio(ratio)
        worm_viscous = gear_viscous(worm_viscous_N_m_s_rad, "worm_viscous_N_m_s_rad")
        output_viscous = gear_viscous(gear_viscous_N_m_s_rad, "gear_viscous_N_m_s_rad")
        loss = directional_gear_loss(friction_model, parameterization, efficiency_wg, efficiency_gw,
            pressure_angle_deg, lead_angle_deg, friction_coefficient, power_threshold_W,
            temperature_table_K, efficiency_wg_table, efficiency_gw_table)
        return new(coefficient, worm_viscous, output_viscous, loss)
    end
end

port_domains(gear::WormGear) = gear_port_domains(gear, (MechanicalRotational, MechanicalRotational))
component_internals(::WormGear) = 2

function Base.:(==)(left::WormGear, right::WormGear)
    return left.gear_coefficient == right.gear_coefficient &&
        left.worm_viscous_N_m_s_rad == right.worm_viscous_N_m_s_rad &&
        left.gear_viscous_N_m_s_rad == right.gear_viscous_N_m_s_rad && left.loss == right.loss
end

function evaluate!(residual, jacobian, gear::WormGear, view, point, mode)
    worm_node = port_node(view, 1)
    gear_node = port_node(view, 2)
    constraint_row = view.internals[1]
    multiplier_column = view.internals[2]
    gear_torque_N_m = internal(point, view, 1)
    worm_torque_N_m = internal(point, view, 2)
    worm_speed_rad_s = across(point, view, 1)
    gear_speed_rad_s = across(point, view, 2)
    coefficient = gear.gear_coefficient
    worm_viscous = gear.worm_viscous_N_m_s_rad
    output_viscous = gear.gear_viscous_N_m_s_rad

    # 맞물림 토크에 각 축의 절대 속도에 비례하는 점성 토크를 더한다.
    add_flow!(residual, view, 1, worm_torque_N_m + worm_viscous * worm_speed_rad_s)
    add_flow!(residual, view, 2, gear_torque_N_m + output_viscous * gear_speed_rad_s)
    add_jacobian!(jacobian, worm_node, multiplier_column, 1.0)
    add_jacobian!(jacobian, gear_node, constraint_row, 1.0)
    add_jacobian!(jacobian, worm_node, worm_node, worm_viscous)
    add_jacobian!(jacobian, gear_node, gear_node, output_viscous)

    # 기어비로 속도 제약과 G의 이상 토크를 정한다.
    add_equation!(residual, view, 1, worm_speed_rad_s + coefficient * gear_speed_rad_s)
    add_jacobian!(jacobian, constraint_row, worm_node, 1.0)
    add_jacobian!(jacobian, constraint_row, gear_node, coefficient)
    stamp_gear_loss!(residual, jacobian, gear.loss, view, point, mode,
        gear_torque_N_m, gear_speed_rad_s, coefficient, worm_torque_N_m, gear_node, 0, 3)

    if gear_has_heat(gear)
        viscous_heat_W = worm_viscous * worm_speed_rad_s^2 + output_viscous * gear_speed_rad_s^2
        heat_node = stamp_gear_heat!(residual, jacobian, view, 3, gear_node, 0,
            gear_torque_N_m, coefficient, worm_torque_N_m, gear_speed_rad_s, viscous_heat_W)
        add_jacobian!(jacobian, heat_node, worm_node, -2 * worm_viscous * worm_speed_rad_s)
        add_jacobian!(jacobian, heat_node, gear_node, -2 * output_viscous * gear_speed_rad_s)
    end
    return nothing
end

"""
    Leadscrew(; lead_m=0.015, thread_direction=:right, friction_model=:none, parameterization=:geometry, ...)

나사 각속도 `ω_S` [rad/s]와 너트 속도 `v_N` [m/s]는 `ω_S − σ (2π/ℓ) v_N = 0`을 만족한다.
ℓ은 리드 [m/rev]이고 오른나사는 σ = +1, 왼나사는 σ = −1이다.
맞물림 힘과 토크는 `t_N c(4t_N v_N/p_th) = −σ (2π/ℓ) λ`로 연결한다.
S에는 점성 토크 `μ ω_S`를 더하며 `:temperature`이면 맞물림과 점성 손실을 H로 내보낸다.
"""
struct Leadscrew <: LossGear
    nut_coefficient_rad_m::Float64
    screw_viscous_N_m_s_rad::Float64
    loss::GearLoss

    function Leadscrew(; lead_m=0.015, thread_direction=:right, friction_model=:none, parameterization=:geometry,
            lead_angle_deg=15, thread_half_angle_deg=14.5, friction_coefficient=0.08,
            efficiency_sn=0.75, efficiency_ns=0.45, power_threshold_W=0.001,
            temperature_table_K=[280, 300, 320], efficiency_sn_table=[0.75, 0.65, 0.6],
            efficiency_ns_table=[0.5, 0.45, 0.4], screw_viscous_N_m_s_rad=0)
        lead = positive_planetary_parameter(lead_m, "lead_m")
        coefficient_rad_m = -gear_thread_sign(thread_direction) * (2π) / lead
        viscous = gear_viscous(screw_viscous_N_m_s_rad, "screw_viscous_N_m_s_rad")
        loss = directional_gear_loss(friction_model, parameterization, efficiency_sn, efficiency_ns,
            thread_half_angle_deg, lead_angle_deg, friction_coefficient, power_threshold_W,
            temperature_table_K, efficiency_sn_table, efficiency_ns_table; lowest_geometry_backdrive=-Inf)
        return new(coefficient_rad_m, viscous, loss)
    end
end

port_domains(gear::Leadscrew) = gear_port_domains(gear, (MechanicalRotational, MechanicalTranslational))
component_internals(::Leadscrew) = 2

function Base.:(==)(left::Leadscrew, right::Leadscrew)
    return left.nut_coefficient_rad_m == right.nut_coefficient_rad_m &&
        left.screw_viscous_N_m_s_rad == right.screw_viscous_N_m_s_rad && left.loss == right.loss
end

function evaluate!(residual, jacobian, gear::Leadscrew, view, point, mode)
    screw_node = port_node(view, 1)
    nut_node = port_node(view, 2)
    constraint_row = view.internals[1]
    multiplier_column = view.internals[2]
    nut_force_N = internal(point, view, 1)
    screw_torque_N_m = internal(point, view, 2)
    screw_speed_rad_s = across(point, view, 1)
    nut_speed_m_s = across(point, view, 2)
    coefficient_rad_m = gear.nut_coefficient_rad_m
    viscous = gear.screw_viscous_N_m_s_rad

    # 나사에만 점성 토크를 더한다.
    add_flow!(residual, view, 1, screw_torque_N_m + viscous * screw_speed_rad_s)
    add_flow!(residual, view, 2, nut_force_N)
    add_jacobian!(jacobian, screw_node, multiplier_column, 1.0)
    add_jacobian!(jacobian, nut_node, constraint_row, 1.0)
    add_jacobian!(jacobian, screw_node, screw_node, viscous)

    # 리드로 너트의 직선 속도와 이상 힘을 나사의 회전량에 연결한다.
    add_equation!(residual, view, 1, screw_speed_rad_s + coefficient_rad_m * nut_speed_m_s)
    add_jacobian!(jacobian, constraint_row, screw_node, 1.0)
    add_jacobian!(jacobian, constraint_row, nut_node, coefficient_rad_m)
    stamp_gear_loss!(residual, jacobian, gear.loss, view, point, mode,
        nut_force_N, nut_speed_m_s, coefficient_rad_m, screw_torque_N_m, nut_node, 0, 3)

    if gear_has_heat(gear)
        heat_node = stamp_gear_heat!(residual, jacobian, view, 3, nut_node, 0,
            nut_force_N, coefficient_rad_m, screw_torque_N_m, nut_speed_m_s, viscous * screw_speed_rad_s^2)
        add_jacobian!(jacobian, heat_node, screw_node, -2 * viscous * screw_speed_rad_s)
    end
    return nothing
end

"""
    CycloidalDrive(; cycloid_teeth=20, ring_teeth=24, ring_rotation=false, friction_model=:none, ...)

포트 (B, F), 또는 링이 회전할 때 (B, R, F)에 `rω_B − (1+r)ω_R + ω_F = 0`을 적용한다.
`r = (n_R − n_C)/n_C`이고 고정 링에서는 `ω_R = 0` [rad/s]이다.
맞물림 토크 [N·m]는 `t_B c(4t_B ω_B/p_th) = r λ`, `t_F = λ`, `t_R = −t_B − λ`다.
손실 계수의 구동 방향 효율은 `efficiency_fb`다. 포트 H가 있으면 `Q = (t_B − rλ)ω_B` [W]를 내보낸다.
"""
struct CycloidalDrive <: LossGear
    ratio::Float64
    ring_rotation::Bool
    loss::GearLoss

    function CycloidalDrive(; cycloid_teeth=20, ring_teeth=24, ring_rotation=false, friction_model=:none,
            efficiency_bf=0.9, efficiency_fb=0.05, power_threshold_W=0.001,
            temperature_table_K=[280, 300, 320], efficiency_bf_table=[0.95, 0.85, 0.8],
            efficiency_fb_table=[0.1, 0.05, 0.03])
        cycloid_count = positive_planetary_parameter(cycloid_teeth, "cycloid_teeth")
        ring_count = positive_planetary_parameter(ring_teeth, "ring_teeth")
        if ring_count <= cycloid_count
            throw(ArgumentError("ring_teeth must exceed cycloid_teeth"))
        end
        check_gear_flag(ring_rotation, "ring_rotation")
        drive = planetary_efficiency_value(efficiency_fb)
        reverse = planetary_efficiency_value(efficiency_bf)
        loss = checked_gear_loss(friction_model, drive, reverse, power_threshold_W,
            temperature_table_K, efficiency_fb_table, efficiency_bf_table)
        return new((ring_count - cycloid_count) / cycloid_count, ring_rotation, loss)
    end
end

port_domains(gear::CycloidalDrive) = planetary_port_domains(gear.ring_rotation ? 3 : 2, gear_has_heat(gear))
component_internals(::CycloidalDrive) = 2

function Base.:(==)(left::CycloidalDrive, right::CycloidalDrive)
    return left.ratio == right.ratio && left.ring_rotation == right.ring_rotation && left.loss == right.loss
end

function evaluate!(residual, jacobian, gear::CycloidalDrive, view, point, mode)
    follower_port = gear.ring_rotation ? 3 : 2
    base_node = port_node(view, 1)
    follower_node = port_node(view, follower_port)
    constraint_row = view.internals[1]
    multiplier_column = view.internals[2]
    base_torque_N_m = internal(point, view, 1)
    follower_torque_N_m = internal(point, view, 2)
    base_speed_rad_s = across(point, view, 1)
    follower_speed_rad_s = across(point, view, follower_port)

    # 자유 링에는 B와 F의 맞물림 토크 합이 반대 부호로 들어간다.
    add_flow!(residual, view, 1, base_torque_N_m)
    add_flow!(residual, view, follower_port, follower_torque_N_m)
    add_jacobian!(jacobian, base_node, constraint_row, 1.0)
    add_jacobian!(jacobian, follower_node, multiplier_column, 1.0)
    speed_constraint_rad_s = gear.ratio * base_speed_rad_s
    if gear.ring_rotation
        ring_node = port_node(view, 2)
        ring_speed_rad_s = across(point, view, 2)
        ring_coefficient = -(1 + gear.ratio)
        speed_constraint_rad_s += ring_coefficient * ring_speed_rad_s
        add_flow!(residual, view, 2, -base_torque_N_m - follower_torque_N_m)
        add_jacobian!(jacobian, ring_node, constraint_row, -1.0)
        add_jacobian!(jacobian, ring_node, multiplier_column, -1.0)
        add_jacobian!(jacobian, constraint_row, ring_node, ring_coefficient)
    end
    add_equation!(residual, view, 1, speed_constraint_rad_s + follower_speed_rad_s)
    add_jacobian!(jacobian, constraint_row, base_node, gear.ratio)
    add_jacobian!(jacobian, constraint_row, follower_node, 1.0)

    # 링의 고정 여부와 관계없이 손실은 B의 절대 속도로 계산한다.
    heat_port = follower_port + 1
    stamp_gear_loss!(residual, jacobian, gear.loss, view, point, mode,
        base_torque_N_m, base_speed_rad_s, gear.ratio, follower_torque_N_m, base_node, 0, heat_port)
    if gear_has_heat(gear)
        stamp_gear_heat!(residual, jacobian, view, heat_port, base_node, 0,
            base_torque_N_m, gear.ratio, follower_torque_N_m, base_speed_rad_s, 0.0)
    end
    return nothing
end

"""
    SunPlanetBevel(; ratio=2, orientation=:left, friction_model=:none, efficiency=0.9, ...)

포트 (C, P, S)의 각속도 [rad/s]에서 `w = ω_S − ω_C = σ g ω_P`다.
`g = N_P/N_S`이며 `:left`는 σ = +1, `:right`는 σ = −1이다.
맞물림 토크 [N·m]는 `t_S c(4t_S w/p_th) = λ`, `t_C = −t_S`, `t_P = −σg λ`다.
점성 토크 `μw`는 S에서 C로 흐르고, `:temperature`이면 H로 `Q = (t_S − λ)w + μw²` [W]를 내보낸다.
"""
struct SunPlanetBevel <: LossGear
    planet_coefficient::Float64
    viscous_N_m_s_rad::Float64
    loss::GearLoss

    function SunPlanetBevel(; ratio=2, orientation=:left, friction_model=:none, efficiency=0.9,
            power_threshold_W=0.001, temperature_table_K=[280, 300, 320],
            efficiency_table=[0.95, 0.9, 0.85], viscous_N_m_s_rad=0)
        checked_ratio = positive_planetary_parameter(ratio, "ratio")
        if orientation ∉ (:left, :right)
            throw(ArgumentError("orientation must be left or right"))
        end
        coefficient = orientation === :left ? -checked_ratio : checked_ratio
        viscous = gear_viscous(viscous_N_m_s_rad, "viscous_N_m_s_rad")
        loss = symmetric_gear_loss(friction_model, efficiency, power_threshold_W, temperature_table_K, efficiency_table)
        return new(coefficient, viscous, loss)
    end
end

port_domains(gear::SunPlanetBevel) = planetary_port_domains(3, gear_has_heat(gear))
component_internals(::SunPlanetBevel) = 2

function Base.:(==)(left::SunPlanetBevel, right::SunPlanetBevel)
    return left.planet_coefficient == right.planet_coefficient &&
        left.viscous_N_m_s_rad == right.viscous_N_m_s_rad && left.loss == right.loss
end

function evaluate!(residual, jacobian, gear::SunPlanetBevel, view, point, mode)
    return evaluate_carrier_gear!(residual, jacobian, gear, view, point, mode,
        gear.planet_coefficient, gear.viscous_N_m_s_rad, 0.0)
end

"""
    SunPlanetWormGear(; ratio=25, thread_direction=:right, friction_model=:none, parameterization=:geometry, ...)

포트 (C, W, S)의 각속도 [rad/s]에서 `w = ω_S − ω_C = σ ω_W/R`이다.
오른나사는 σ = +1, 왼나사는 σ = −1이다. 맞물림 토크 [N·m]는
`t_S c(4t_S w/p_th) = λ`, `t_C = −t_S`, `t_W = −σλ/R`을 만족한다.
`μ_SC w`는 S에서 C로 흐르고 `μ_WC ω_W`는 W에서 접지로 흐른다.
`:temperature`이면 H로 `Q = (t_S − λ)w + μ_SC w² + μ_WC ω_W²` [W]를 내보낸다.
"""
struct SunPlanetWormGear <: LossGear
    worm_coefficient::Float64
    worm_carrier_viscous_N_m_s_rad::Float64
    sun_carrier_viscous_N_m_s_rad::Float64
    loss::GearLoss

    function SunPlanetWormGear(; ratio=25, thread_direction=:right, friction_model=:none,
            parameterization=:geometry, pressure_angle_deg=17.5, lead_angle_deg=20, friction_coefficient=0.08,
            efficiency_wg=0.74, efficiency_gw=0.65, power_threshold_W=0.001,
            temperature_table_K=[280, 300, 320], efficiency_wg_table=[0.75, 0.65, 0.6],
            efficiency_gw_table=[0.5, 0.45, 0.4], worm_carrier_viscous_N_m_s_rad=0, sun_carrier_viscous_N_m_s_rad=0)
        coefficient = -gear_thread_sign(thread_direction) / worm_ratio(ratio)
        worm_viscous = gear_viscous(worm_carrier_viscous_N_m_s_rad, "worm_carrier_viscous_N_m_s_rad")
        sun_viscous = gear_viscous(sun_carrier_viscous_N_m_s_rad, "sun_carrier_viscous_N_m_s_rad")
        loss = directional_gear_loss(friction_model, parameterization, efficiency_wg, efficiency_gw,
            pressure_angle_deg, lead_angle_deg, friction_coefficient, power_threshold_W,
            temperature_table_K, efficiency_wg_table, efficiency_gw_table)
        return new(coefficient, worm_viscous, sun_viscous, loss)
    end
end

port_domains(gear::SunPlanetWormGear) = planetary_port_domains(3, gear_has_heat(gear))
component_internals(::SunPlanetWormGear) = 2

function Base.:(==)(left::SunPlanetWormGear, right::SunPlanetWormGear)
    return left.worm_coefficient == right.worm_coefficient &&
        left.worm_carrier_viscous_N_m_s_rad == right.worm_carrier_viscous_N_m_s_rad &&
        left.sun_carrier_viscous_N_m_s_rad == right.sun_carrier_viscous_N_m_s_rad && left.loss == right.loss
end

function evaluate!(residual, jacobian, gear::SunPlanetWormGear, view, point, mode)
    return evaluate_carrier_gear!(residual, jacobian, gear, view, point, mode,
        gear.worm_coefficient, gear.sun_carrier_viscous_N_m_s_rad, gear.worm_carrier_viscous_N_m_s_rad)
end

# 두 운반대 부품은 전달 포트의 계수와 접지 점성만 다르다.
function evaluate_carrier_gear!(residual, jacobian, gear, view, point, mode,
        transfer_coefficient, relative_viscous, transfer_viscous)
    carrier_node = port_node(view, 1)
    transfer_node = port_node(view, 2)
    sun_node = port_node(view, 3)
    constraint_row = view.internals[1]
    multiplier_column = view.internals[2]
    sun_torque_N_m = internal(point, view, 1)
    multiplier = internal(point, view, 2)
    carrier_speed_rad_s = across(point, view, 1)
    transfer_speed_rad_s = across(point, view, 2)
    sun_speed_rad_s = across(point, view, 3)
    relative_speed_rad_s = sun_speed_rad_s - carrier_speed_rad_s

    # 해와 운반대의 토크는 반대 부호다. 전달 축 점성은 접지가 기준이다.
    sun_flow_N_m = sun_torque_N_m + relative_viscous * relative_speed_rad_s
    add_flow!(residual, view, 1, -sun_flow_N_m)
    add_flow!(residual, view, 2, transfer_coefficient * multiplier + transfer_viscous * transfer_speed_rad_s)
    add_flow!(residual, view, 3, sun_flow_N_m)
    stamp_internal_flow!(jacobian, view, 3, 1, 1, 1.0)
    add_jacobian!(jacobian, transfer_node, multiplier_column, transfer_coefficient)
    stamp_conductance!(jacobian, view, 3, 1, relative_viscous)
    add_jacobian!(jacobian, transfer_node, transfer_node, transfer_viscous)

    # 속도 제약과 운반대 기준의 손실 식을 각각 조립한다.
    add_equation!(residual, view, 1, -carrier_speed_rad_s + transfer_coefficient * transfer_speed_rad_s + sun_speed_rad_s)
    add_jacobian!(jacobian, constraint_row, carrier_node, -1.0)
    add_jacobian!(jacobian, constraint_row, transfer_node, transfer_coefficient)
    add_jacobian!(jacobian, constraint_row, sun_node, 1.0)
    stamp_gear_loss!(residual, jacobian, gear.loss, view, point, mode,
        sun_torque_N_m, relative_speed_rad_s, 1.0, multiplier, sun_node, carrier_node, 4)

    if gear_has_heat(gear)
        viscous_heat_W = transfer_viscous * transfer_speed_rad_s^2 + relative_viscous * relative_speed_rad_s^2
        heat_node = stamp_gear_heat!(residual, jacobian, view, 4, sun_node, carrier_node,
            sun_torque_N_m, 1.0, multiplier, relative_speed_rad_s, viscous_heat_W)
        relative_heat_slope = 2 * relative_viscous * relative_speed_rad_s
        add_jacobian!(jacobian, heat_node, sun_node, -relative_heat_slope)
        add_jacobian!(jacobian, heat_node, carrier_node, relative_heat_slope)
        add_jacobian!(jacobian, heat_node, transfer_node, -2 * transfer_viscous * transfer_speed_rad_s)
    end
    return nothing
end
