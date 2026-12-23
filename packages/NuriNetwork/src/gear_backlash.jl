# 백래시 기어의 맞물림, 열 전달과 충돌 되맞춤을 조립한다.

"""
    SimpleGearBacklash(; hard_stop_model=:smooth, backlash_m=1e-6, base_radius_m=0.1, ...)

B, F의 상대 원주 속도 `v = r(ω_B − s g ω_F)` [m/s]를 적분해 백래시 위치 x [m]를 구한다.
접촉력 f [N]은 B에 `t_B = r f` [N·m]를 가하고, F에는 효율을 반영한 `−s g λ`를 가한다.
열 모델은 H로 손실을 보내며, 충돌 열 저장소 E [J]는 `dE/dt = −E/τ`를 따른다.
기어의 손실 키워드는 `SimpleGear`와 같다.
"""
struct SimpleGearBacklash <: LossGear
    gear::SimpleGear
    hard_stop_model::Symbol
    backlash_m::Float64
    base_radius_m::Float64
    transition_m::Float64
    stiffness_N_m::Float64
    damping_N_s_m::Float64
    restitution::Float64
    velocity_tolerance_m_s::Float64
    force_tolerance_N::Float64
    thermal_time_constant_s::Float64
    initial_position_m::Float64

    function SimpleGearBacklash(; hard_stop_model=:smooth, backlash_m=1e-6, base_radius_m=0.1,
            transition_m=1e-7, stiffness_N_m=1e6, damping_N_s_m=1e3, restitution=0.7,
            velocity_tolerance_m_s=1e-3, force_tolerance_N=1e-3, thermal_time_constant_s=0.1,
            initial_position_m=0, gear_keywords...)
        gear = SimpleGear(; gear_keywords...)
        backlash_m = mechanism_parameter(backlash_m, "backlash_m")
        base_radius_m = mechanism_parameter(base_radius_m, "base_radius_m")
        transition_m = mechanism_parameter(transition_m, "transition_m")
        stiffness_N_m = mechanism_parameter(stiffness_N_m, "stiffness_N_m")
        damping_N_s_m = mechanism_parameter(damping_N_s_m, "damping_N_s_m")
        restitution = mechanism_parameter(restitution, "restitution")
        velocity_tolerance_m_s = mechanism_parameter(velocity_tolerance_m_s, "velocity_tolerance_m_s")
        force_tolerance_N = mechanism_parameter(force_tolerance_N, "force_tolerance_N")
        thermal_time_constant_s = mechanism_parameter(thermal_time_constant_s, "thermal_time_constant_s")
        initial_position_m = mechanism_parameter(initial_position_m, "initial_position_m")

        if backlash_m <= 0
            throw(ArgumentError("backlash_m must be positive"))
        end
        if base_radius_m <= 0
            throw(ArgumentError("base_radius_m must be positive"))
        end
        if !isa(hard_stop_model, Symbol) || hard_stop_model ∉ (:smooth, :full_undamped, :full_damped, :impact)
            throw(ArgumentError("hard_stop_model must be :smooth, :full_undamped, :full_damped, or :impact"))
        end
        if hard_stop_model === :impact
            if restitution < 0 || restitution > 1
                throw(ArgumentError("restitution must be between 0 and 1"))
            end
            if velocity_tolerance_m_s < 0
                throw(ArgumentError("velocity_tolerance_m_s must be nonnegative"))
            end
            if force_tolerance_N < 0
                throw(ArgumentError("force_tolerance_N must be nonnegative"))
            end
            if thermal_time_constant_s <= 0
                throw(ArgumentError("thermal_time_constant_s must be positive"))
            end
            if abs(initial_position_m) >= backlash_m / 2
                throw(ArgumentError("initial_position_m must be strictly inside the backlash for :impact"))
            end
        else
            if stiffness_N_m <= 0
                throw(ArgumentError("stiffness_N_m must be positive"))
            end
            if damping_N_s_m <= 0
                throw(ArgumentError("damping_N_s_m must be positive"))
            end
            if hard_stop_model === :smooth && transition_m <= 0
                throw(ArgumentError("transition_m must be positive"))
            end
        end
        return new(gear, hard_stop_model, backlash_m, base_radius_m, transition_m, stiffness_N_m,
            damping_N_s_m, restitution, velocity_tolerance_m_s, force_tolerance_N,
            thermal_time_constant_s, initial_position_m)
    end
end

function Base.:(==)(left::SimpleGearBacklash, right::SimpleGearBacklash)
    for field in fieldnames(SimpleGearBacklash)
        if getfield(left, field) != getfield(right, field)
            return false
        end
    end
    return true
end

gear_has_heat(component::SimpleGearBacklash) = gear_has_heat(component.gear)
port_domains(component::SimpleGearBacklash) = port_domains(component.gear)
is_linear(::SimpleGearBacklash) = false
backlash_is_impact(component) = component.hard_stop_model === :impact
backlash_stores_heat(component) = backlash_is_impact(component) && gear_has_heat(component)
component_internals(component::SimpleGearBacklash) = backlash_is_impact(component) ? 1 : 0
component_states(component::SimpleGearBacklash) = backlash_stores_heat(component) ? 2 : 1
initial_states(component::SimpleGearBacklash) = backlash_stores_heat(component) ?
    [component.initial_position_m, 0.0] : [component.initial_position_m]
momentum_states(component::SimpleGearBacklash) = backlash_stores_heat(component) ? (2,) : ()

# 회로망에는 정수 모드를 전달하고, 부품 안에서는 접촉과 손실 모드를 이름으로 구분한다.
# 손실 모드는 SimpleGear의 사분면과 표 구간 배치를 그대로 쓴다.
struct GearBacklashMode
    contact::Int
    loss::Int
end

const BACKLASH_CONTACT_MODES = -4:10
@enum BacklashResetChannel begin
    BacklashBounceUpper = 5
    BacklashBounceLower
    BacklashAttachUpper
    BacklashAttachLower
    BacklashReleaseUpper
    BacklashReleaseLower
end

function encode_backlash_mode(contact, loss)
    return contact - first(BACKLASH_CONTACT_MODES) + length(BACKLASH_CONTACT_MODES) * loss
end

function decode_backlash_mode(mode)
    loss, contact = divrem(mode, length(BACKLASH_CONTACT_MODES))
    return GearBacklashMode(BACKLASH_CONTACT_MODES[contact + 1], loss)
end

backlash_is_probe(mode::GearBacklashMode) = mode.contact >= Int(BacklashBounceUpper)
backlash_wall(component, side) = side * (component.backlash_m / 2)

# 대칭 벽의 매개변수를 공용 Hard Stop 감시 함수에 전달한다.
function backlash_stop(component)
    return (; model=component.hard_stop_model, upper_bound=backlash_wall(component, 1),
        lower_bound=backlash_wall(component, -1), transition=component.transition_m,
        upper_stiffness=component.stiffness_N_m, lower_stiffness=component.stiffness_N_m,
        upper_damping=component.damping_N_s_m, lower_damping=component.damping_N_s_m)
end

function initial_mode(component::SimpleGearBacklash)
    contact = 0
    if !backlash_is_impact(component)
        x = component.initial_position_m
        if abs(x) >= component.backlash_m / 2
            contact = x >= 0 ? 1 : -1
            if component.hard_stop_model === :smooth &&
                    abs(x) >= component.backlash_m / 2 + component.transition_m
                contact *= 3
            end
        end
    end
    return encode_backlash_mode(contact, initial_mode(component.gear))
end

backlash_stop_guard_count(component) = component.hard_stop_model === :smooth ? 3 : 2
component_guards(component::SimpleGearBacklash) = backlash_stop_guard_count(component) + component_guards(component.gear)
crosses_from_rest(::SimpleGearBacklash) = true
guard_directions(component::SimpleGearBacklash) =
    ntuple(i -> Int(i <= backlash_stop_guard_count(component)), component_guards(component))

function backlash_zero_force(component, contact)
    return contact == 0 || (component.hard_stop_model === :smooth && iseven(contact))
end

function backlash_wall_loss_mode(component, loss_mode, side)
    if is_load_efficiency_model(component.gear.loss.friction_model)
        positive_torque = -component.gear.signed_ratio * side > 0
        return (loss_mode & ~2) + 2 * Int(positive_torque)
    end
    return loss_mode
end

# 모드가 고정된 순간의 힘 f와 ∂f/∂v다.
@inline function backlash_force(component, x, relative_speed_m_s, contact)
    if backlash_zero_force(component, contact)
        return 0.0, 0.0
    end
    side = sign(contact)
    penetration_m = x - backlash_wall(component, side)
    spring_force_N = component.stiffness_N_m * penetration_m
    if component.hard_stop_model === :smooth && abs(contact) == 1
        weight = hard_stop_blend(clamp(side * penetration_m / component.transition_m, 0.0, 1.0))
        return weight * (spring_force_N + component.damping_N_s_m * relative_speed_m_s), weight * component.damping_N_s_m
    elseif component.hard_stop_model === :full_undamped && abs(contact) == 2
        return spring_force_N, 0.0
    end
    return spring_force_N + component.damping_N_s_m * relative_speed_m_s, component.damping_N_s_m
end

# 잘린 모드에서는 벽에서 되돌아오며 감소하는 탄성 에너지가 열로 나간다.
@inline function backlash_contact_heat(component, x, relative_speed_m_s, contact, force_per_speed)
    if component.hard_stop_model === :smooth && contact != 0 && iseven(contact)
        penetration_m = x - backlash_wall(component, sign(contact))
        weight = abs(contact) == 2 ?
            hard_stop_blend(clamp(abs(penetration_m) / component.transition_m, 0.0, 1.0)) : 1.0
        heat_per_speed = -weight * component.stiffness_N_m * penetration_m
        return heat_per_speed * relative_speed_m_s, heat_per_speed
    end
    return force_per_speed * relative_speed_m_s^2, 2 * force_per_speed * relative_speed_m_s
end

# λ와 t_B, ω_B, ω_F, T에 대한 편미분을 순서대로 반환한다.
@inline function backlash_mesh(gear, t_B, omega_base_rad_s, omega_follower_rad_s, T, loss_mode, for_guard=false)
    loss = gear.loss
    if loss.friction_model === :none
        return t_B, 1.0, 0.0, 0.0, 0.0
    elseif !is_load_efficiency_model(loss.friction_model)
        factor, factor_per_power, factor_per_K =
            gear_loss_coefficient(loss, t_B, omega_base_rad_s, T, loss_mode)
        power_argument = 4 * t_B * omega_base_rad_s / loss.power_threshold_W
        return factor * t_B, factor + factor_per_power * power_argument,
            factor_per_power * 4 * t_B^2 / loss.power_threshold_W, 0.0, t_B * factor_per_K
    end

    parameters = gear.load_efficiency
    transition = tanh(4 * omega_follower_rad_s / parameters.speed_threshold_rad_s)
    transition_per_rad_s = (1 - transition^2) * 4 / parameters.speed_threshold_rad_s
    speed_sign = isodd(loss_mode) ? 1 : -1
    torque_sign = isodd(loss_mode ÷ 2) ? 1 : -1
    speed_factor = speed_sign * transition
    if loss.friction_model === :temperature_load
        efficiency, efficiency_per_K, efficiency_per_N_m = gear_load_table_efficiency(gear, T, t_B, loss_mode)
        input_efficiency = efficiency
        output_efficiency = efficiency
    else
        idle_fraction = abs(gear.signed_ratio) * parameters.no_load_torque_N_m / parameters.nominal_output_torque_N_m
        input_efficiency = parameters.nominal_efficiency + idle_fraction
        output_efficiency = 1 / (1 / parameters.nominal_efficiency - idle_fraction)
        efficiency_per_K = 0.0
        efficiency_per_N_m = 0.0
    end

    # 양쪽 사분면에서 λ = t_B · 계수로 쓰고, 표를 쓰면 계수의 부하 미분도 더한다.
    if speed_sign * torque_sign < 0
        factor = 1 - speed_factor * (1 - output_efficiency)
        multiplier_N_m = for_guard ? t_B / (1 / factor) : t_B * factor
        return multiplier_N_m, factor + t_B * speed_factor * efficiency_per_N_m, 0.0,
            -t_B * (1 - output_efficiency) * speed_sign * transition_per_rad_s,
            t_B * speed_factor * efficiency_per_K
    end
    factor = 1 + speed_factor * (1 / input_efficiency - 1)
    multiplier_N_m = for_guard ? t_B / (1 / factor) : t_B * factor
    return multiplier_N_m, factor - t_B * speed_factor * efficiency_per_N_m / input_efficiency^2, 0.0,
        t_B * (1 / input_efficiency - 1) * speed_sign * transition_per_rad_s,
        -t_B * speed_factor * efficiency_per_K / input_efficiency^2
end

@inline function backlash_idle_torque(gear, omega_follower_rad_s)
    if gear.loss.friction_model !== :load_dependent
        return 0.0, 0.0
    end
    threshold_rad_s = gear.load_efficiency.speed_threshold_rad_s
    transition = tanh(4 * omega_follower_rad_s / threshold_rad_s)
    transition_per_rad_s = (1 - transition^2) * 4 / threshold_rad_s
    signed_idle_N_m = sign(gear.signed_ratio) * gear.load_efficiency.no_load_torque_N_m
    return signed_idle_N_m * transition, signed_idle_N_m * transition_per_rad_s
end

@inline function backlash_probe_slope(component, mode, omega_base_rad_s, omega_follower_rad_s, T)
    channel = BacklashResetChannel(mode.contact)
    if channel == BacklashReleaseUpper || channel == BacklashReleaseLower
        force_N = channel == BacklashReleaseUpper ? -component.force_tolerance_N : component.force_tolerance_N
        loss_mode = mode.loss
    else
        force_N = 0.0
        side = channel == BacklashBounceUpper || channel == BacklashAttachUpper ? 1 : -1
        loss_mode = backlash_wall_loss_mode(component, mode.loss, side)
    end
    _, tangent = backlash_mesh(component.gear, component.base_radius_m * force_N,
        omega_base_rad_s, omega_follower_rad_s, T, loss_mode)
    return tangent
end

"""
    evaluate!(residual, jacobian, component::SimpleGearBacklash, view, point, mode)

맞물림은 `t_B = r f` [N·m], `t_F = −s g λ`로 조립한다. 충돌 모델의 대수식은
자유에서 `f = 0`, 붙음에서 `r(ω_B − s g ω_F) = 0`, 시험에서 `f = 1`이다.
열 포트 유입량은 `−[(t_B − λ)s g ω_F + μ_B ω_B² + μ_F ω_F² + Q_stop + E/τ]` [W]다.
시험 모드의 Jacobian은 `λ = κ t_B`의 κ를 고정한다.
"""
function evaluate!(residual, jacobian, component::SimpleGearBacklash, view, point, mode)
    modes = decode_backlash_mode(mode)
    gear = component.gear
    signed_ratio = gear.signed_ratio
    radius_m = component.base_radius_m
    omega_base_rad_s = across(point, view, 1)
    omega_follower_rad_s = across(point, view, 2)
    mesh_speed_rad_s = signed_ratio * omega_follower_rad_s
    T = gear_has_heat(component) ? across(point, view, 3) : 0.0
    x = state(point, view, 1)
    relative_speed_m_s = radius_m * (omega_base_rad_s - mesh_speed_rad_s)
    force_per_speed = 0.0
    if backlash_is_impact(component)
        force_N = internal(point, view, 1)
    else
        force_N, force_per_speed = backlash_force(component, x, relative_speed_m_s, modes.contact)
    end

    # 연속 접촉력의 속도 미분을 t_B = r f에 전파한다.
    t_B = radius_m * force_N
    torque_base_speed = radius_m * (force_per_speed * radius_m)
    torque_follower_speed = radius_m * (-force_per_speed * radius_m * signed_ratio)
    if backlash_is_probe(modes)
        tangent = backlash_probe_slope(component, modes, omega_base_rad_s, omega_follower_rad_s, T)
        multiplier = tangent * t_B
        multiplier_torque = tangent
        multiplier_base_speed = 0.0
        multiplier_follower_speed = 0.0
        multiplier_K = 0.0
    else
        multiplier, multiplier_torque, multiplier_base_speed, multiplier_follower_speed, multiplier_K =
            backlash_mesh(gear, t_B, omega_base_rad_s, omega_follower_rad_s, T, modes.loss)
    end
    multiplier_base_speed += multiplier_torque * torque_base_speed
    multiplier_follower_speed += multiplier_torque * torque_follower_speed

    # 무부하 토크는 B에 직접 걸린다. F에는 맞물림 토크와 축 점성만 더한다.
    idle_N_m, idle_per_speed = backlash_idle_torque(gear, omega_follower_rad_s)
    base_viscous = gear.base_viscous_N_m_s_rad
    follower_viscous = gear.follower_viscous_N_m_s_rad
    base_node = port_node(view, 1)
    follower_node = port_node(view, 2)
    add_flow!(residual, view, 1, t_B + idle_N_m + base_viscous * omega_base_rad_s)
    add_flow!(residual, view, 2, -signed_ratio * multiplier + follower_viscous * omega_follower_rad_s)
    add_jacobian!(jacobian, base_node, base_node, torque_base_speed + base_viscous)
    add_jacobian!(jacobian, base_node, follower_node, torque_follower_speed + idle_per_speed)
    add_jacobian!(jacobian, follower_node, base_node, -signed_ratio * multiplier_base_speed)
    add_jacobian!(jacobian, follower_node, follower_node, -signed_ratio * multiplier_follower_speed + follower_viscous)

    if gear_has_heat(component)
        heat_node = port_node(view, 3)
        stop_heat_W = 0.0
        stop_heat_per_speed = 0.0
        if !backlash_is_impact(component)
            stop_heat_W, stop_heat_per_speed = backlash_contact_heat(component, x, relative_speed_m_s, modes.contact, force_per_speed)
        end

        # 열은 F 쪽 맞물림 속도로 계산한다. 충돌 저장소는 시정수 τ로 열을 내보낸다.
        heat_W = (t_B - multiplier) * mesh_speed_rad_s +
            base_viscous * omega_base_rad_s^2 + follower_viscous * omega_follower_rad_s^2
        heat_W += stop_heat_W
        if backlash_stores_heat(component)
            heat_W += state(point, view, 2) / component.thermal_time_constant_s
        end
        add_flow!(residual, view, 3, -heat_W)
        heat_base_speed = (torque_base_speed - multiplier_base_speed) * mesh_speed_rad_s +
            2 * base_viscous * omega_base_rad_s + stop_heat_per_speed * radius_m
        heat_follower_speed = (torque_follower_speed - multiplier_follower_speed) * mesh_speed_rad_s +
            (t_B - multiplier) * signed_ratio + 2 * follower_viscous * omega_follower_rad_s -
            stop_heat_per_speed * radius_m * signed_ratio
        add_jacobian!(jacobian, follower_node, heat_node, -signed_ratio * multiplier_K)
        add_jacobian!(jacobian, heat_node, base_node, -heat_base_speed)
        add_jacobian!(jacobian, heat_node, follower_node, -heat_follower_speed)
        add_jacobian!(jacobian, heat_node, heat_node, multiplier_K * mesh_speed_rad_s)
        if backlash_is_impact(component)
            heat_force = (radius_m - multiplier_torque * radius_m) * mesh_speed_rad_s
            add_jacobian!(jacobian, heat_node, view.internals[1], -heat_force)
        end
    end

    if backlash_is_impact(component)
        row = view.internals[1]
        add_jacobian!(jacobian, base_node, row, radius_m)
        add_jacobian!(jacobian, follower_node, row, -signed_ratio * (multiplier_torque * radius_m))
        if modes.contact == 0 || backlash_is_probe(modes)
            target_force_N = backlash_is_probe(modes) ? 1.0 : 0.0
            add_equation!(residual, view, 1, force_N - target_force_N)
            add_jacobian!(jacobian, row, row, 1.0)
        else
            add_equation!(residual, view, 1, relative_speed_m_s)
            add_jacobian!(jacobian, row, base_node, radius_m)
            add_jacobian!(jacobian, row, follower_node, -radius_m * signed_ratio)
        end
    end
    return nothing
end

"""
    state_derivatives!(dx, component::SimpleGearBacklash, view, point, mode)

`dx/dt = r(ω_B − s g ω_F)` [m/s], `dE/dt = −E/τ` [W]를 쓴다.
튐과 붙음 진입을 시험할 때 저장소에 단위 충격량당 `(v⁻ + v⁺)/2`를 더한다.
"""
function state_derivatives!(dx, component::SimpleGearBacklash, view, point, mode)
    relative_speed_m_s = reset_channel_velocity(component, 1, view, point)
    dx[view.states[1]] = relative_speed_m_s
    if backlash_stores_heat(component)
        rate_W = -state(point, view, 2) / component.thermal_time_constant_s
        contact = decode_backlash_mode(mode).contact
        if contact == Int(BacklashBounceUpper) || contact == Int(BacklashBounceLower)
            rate_W += (1 - component.restitution) * relative_speed_m_s / 2
        elseif contact == Int(BacklashAttachUpper) || contact == Int(BacklashAttachLower)
            rate_W += relative_speed_m_s / 2
        end
        dx[view.states[2]] = rate_W
    end
    return nothing
end

@inline function backlash_probe_guards(component, x, force_N, mode)
    if mode.contact == 0
        return x - backlash_wall(component, 1), backlash_wall(component, -1) - x
    elseif backlash_is_probe(mode)
        return -1.0, -1.0
    end
    return -mode.contact * force_N - component.force_tolerance_N, -1.0
end

"""
    guards!(values, component::SimpleGearBacklash, view, point, mode)

Hard Stop의 벽·전이·힘 감시를 먼저 기록한다. 부하 효율은 `ω_B/(s g)`와 `−s g λ`를
감시하며 힘이 0인 모드에서는 토크 부호를 유지한다. 표는 `T − T_k`, `r f − L_k`를 쓴다.
"""
function guards!(values, component::SimpleGearBacklash, view, point, mode)
    modes = decode_backlash_mode(mode)
    gear = component.gear
    omega_base_rad_s = across(point, view, 1)
    omega_follower_rad_s = across(point, view, 2)
    relative_speed_m_s = component.base_radius_m * (omega_base_rad_s - gear.signed_ratio * omega_follower_rad_s)
    x = state(point, view, 1)
    if backlash_is_impact(component)
        force_N = internal(point, view, 1)
        first_guard, second_guard = backlash_probe_guards(component, x, force_N, modes)
    else
        force_N, _ = backlash_force(component, x, relative_speed_m_s, modes.contact)
        first_guard, second_guard, third_guard = hard_stop_guards(backlash_stop(component), x, relative_speed_m_s, modes.contact)
        if component.hard_stop_model === :smooth
            values[view.guards[3]] = third_guard
        end
    end
    values[view.guards[1]] = first_guard
    values[view.guards[2]] = second_guard
    offset = backlash_stop_guard_count(component)
    t_B = component.base_radius_m * force_N
    T = gear_has_heat(component) ? across(point, view, 3) : 0.0

    if is_load_efficiency_model(gear.loss.friction_model)
        values[view.guards[offset + 1]] = omega_base_rad_s / gear.signed_ratio
        if backlash_zero_force(component, modes.contact)
            values[view.guards[offset + 2]] = isodd(modes.loss ÷ 2) ? 1.0 : -1.0
        else
            # 사분면 감시의 토크는 시제품과 같이 t_B/c로 구한다.
            multiplier, = backlash_mesh(gear, t_B, omega_base_rad_s, omega_follower_rad_s, T, modes.loss, true)
            values[view.guards[offset + 2]] = -gear.signed_ratio * multiplier
        end
        offset += 2
    end
    if gear_has_heat(component)
        temperatures_K = gear.loss.temperature_table_K
        for i in eachindex(temperatures_K)
            values[view.guards[offset + i]] = T - temperatures_K[i]
        end
        offset += length(temperatures_K)
    end
    if gear.loss.friction_model === :temperature_load
        loads_N_m = gear.load_efficiency.load_table_N_m
        for i in eachindex(loads_N_m)
            values[view.guards[offset + i]] = t_B - loads_N_m[i]
        end
    end
    return nothing
end

function next_backlash_contact(component, contact, guard)
    if contact == 0
        if guard == 1
            return 1
        elseif guard == 2
            return -1
        end
    elseif component.hard_stop_model === :smooth
        side = sign(contact)
        if guard == 1
            return abs(contact) <= 2 ? 0 : contact - 2 * side
        elseif guard == 2 && abs(contact) <= 2
            return contact + 2 * side
        elseif guard == 3
            return isodd(contact) ? contact + side : contact - side
        end
    elseif guard == 1
        return 0
    elseif component.hard_stop_model === :full_undamped && guard == 2
        return 3 * sign(contact) - contact
    end
    return contact
end

function next_mode(component::SimpleGearBacklash, mode, guard)
    modes = decode_backlash_mode(mode)
    stop_count = backlash_stop_guard_count(component)
    if guard > stop_count
        loss_mode = next_mode(component.gear, modes.loss, guard - stop_count)
        return encode_backlash_mode(modes.contact, loss_mode)
    elseif backlash_is_impact(component)
        return mode
    end
    contact = next_backlash_contact(component, modes.contact, guard)
    loss_mode = modes.loss
    if backlash_zero_force(component, modes.contact) && !backlash_zero_force(component, contact)
        loss_mode = backlash_wall_loss_mode(component, loss_mode, sign(contact))
    end
    return encode_backlash_mode(contact, loss_mode)
end

function settled_mode(component::SimpleGearBacklash, view, point, mode)
    modes = decode_backlash_mode(mode)
    if backlash_is_probe(modes)
        return mode
    end
    gear = component.gear
    model = gear.loss.friction_model
    if model === :none || model === :constant
        return mode
    end

    T = gear_has_heat(component) ? across(point, view, 3) : 0.0
    if model === :temperature
        loss_mode = settled_gear_load_interval(gear.loss.temperature_table_K, T, modes.loss)
        return encode_backlash_mode(modes.contact, loss_mode)
    end

    omega_base_rad_s = across(point, view, 1)
    omega_follower_rad_s = across(point, view, 2)
    speed_at_base_rad_s = omega_base_rad_s / gear.signed_ratio
    positive_speed = speed_at_base_rad_s > 0 || (speed_at_base_rad_s == 0 && isodd(modes.loss))
    positive_torque = isodd(modes.loss ÷ 2)
    if backlash_is_impact(component)
        force_N = internal(point, view, 1)
    else
        relative_speed_m_s = component.base_radius_m * (omega_base_rad_s - gear.signed_ratio * omega_follower_rad_s)
        force_N, _ = backlash_force(component, state(point, view, 1), relative_speed_m_s, modes.contact)
    end
    t_B = component.base_radius_m * force_N
    if !backlash_zero_force(component, modes.contact)
        multiplier, = backlash_mesh(gear, t_B, omega_base_rad_s, omega_follower_rad_s, T, modes.loss, true)
        follower_torque_N_m = -gear.signed_ratio * multiplier
        if follower_torque_N_m != 0
            positive_torque = follower_torque_N_m > 0
        end
    end
    quadrant = Int(positive_speed) + 2 * Int(positive_torque)
    if model === :load_dependent
        return encode_backlash_mode(modes.contact, quadrant)
    end

    temperatures_K = gear.loss.temperature_table_K
    temperature_interval, load_interval = gear_load_intervals(modes.loss, length(temperatures_K))
    temperature_interval = settled_gear_load_interval(temperatures_K, T, temperature_interval)
    load_interval = settled_gear_load_interval(gear.load_efficiency.load_table_N_m, t_B, load_interval)
    loss_mode = quadrant + 4 * (temperature_interval + (length(temperatures_K) + 1) * load_interval)
    return encode_backlash_mode(modes.contact, loss_mode)
end

"""
    reset_channel_velocity(component::SimpleGearBacklash, channel, view, point)

충격량으로 맞출 상대 속도는 `v = r(ω_B − s g ω_F)` [m/s]다.
"""
function reset_channel_velocity(component::SimpleGearBacklash, channel, view, point)
    return component.base_radius_m * (across(point, view, 1) - component.gear.signed_ratio * across(point, view, 2))
end

reset_free_mode(::SimpleGearBacklash, mode, channel) = encode_backlash_mode(0, decode_backlash_mode(mode).loss)
reset_probe_mode(::SimpleGearBacklash, mode, channel) = encode_backlash_mode(Int(channel), decode_backlash_mode(mode).loss)
resolves_after_reset(::SimpleGearBacklash) = true
mode_after_reset(component::SimpleGearBacklash, old_mode, new_mode, view, point) =
    settled_mode(component, view, point, new_mode)

"""
    velocity_reset(component::SimpleGearBacklash, mode, guard, view, point)

벽 진입에서 `v⁺ = −e v⁻`로 튀거나 `v⁺ = 0`으로 붙는다. 접촉력이 반대로 허용 힘을
넘으면 `v⁺ = ∓v_tol` [m/s]로 떨어진다. 되맞춤 경로는 사건 종류와 벽을 함께 나타낸다.
"""
function velocity_reset(component::SimpleGearBacklash, mode, guard, view, point)
    if !backlash_is_impact(component) || guard > 2
        return nothing
    end
    modes = decode_backlash_mode(mode)
    if modes.contact == 0
        side = guard == 1 ? 1 : -1
        bound_m = backlash_wall(component, side)
        relative_speed_m_s = reset_channel_velocity(component, 1, view, point)
        if side * relative_speed_m_s > component.velocity_tolerance_m_s && component.restitution > 0
            channel = side > 0 ? BacklashBounceUpper : BacklashBounceLower
            return mode, -component.restitution * relative_speed_m_s, bound_m, channel
        end
        loss_mode = backlash_wall_loss_mode(component, modes.loss, side)
        channel = side > 0 ? BacklashAttachUpper : BacklashAttachLower
        return encode_backlash_mode(side, loss_mode), 0.0, bound_m, channel
    elseif guard == 1 && !backlash_is_probe(modes)
        channel = modes.contact > 0 ? BacklashReleaseUpper : BacklashReleaseLower
        target_speed_m_s = -modes.contact * component.velocity_tolerance_m_s
        return encode_backlash_mode(0, modes.loss), target_speed_m_s, nothing, channel
    end
    return nothing
end
