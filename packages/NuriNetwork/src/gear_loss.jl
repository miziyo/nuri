# 맞물림 손실 계수와 온도표를 계산한다.

abstract type LossGear <: Component end

struct GearLoss
    friction_model::Symbol
    efficiency_drive::Float64
    efficiency_reverse::Float64
    power_threshold_W::Float64
    temperature_table_K::Vector{Float64}
    efficiency_drive_table::Vector{Float64}
    efficiency_reverse_table::Vector{Float64}
end

function Base.:(==)(left::GearLoss, right::GearLoss)
    return left.friction_model == right.friction_model &&
        left.efficiency_drive == right.efficiency_drive &&
        left.efficiency_reverse == right.efficiency_reverse &&
        left.power_threshold_W == right.power_threshold_W &&
        left.temperature_table_K == right.temperature_table_K &&
        left.efficiency_drive_table == right.efficiency_drive_table &&
        left.efficiency_reverse_table == right.efficiency_reverse_table
end

function checked_gear_loss(friction_model, efficiency_drive, efficiency_reverse, power_threshold_W,
        temperature_table_K, efficiency_drive_table, efficiency_reverse_table)
    if friction_model ∉ (:none, :constant, :temperature)
        throw(ArgumentError("unknown gear friction model $friction_model"))
    end
    threshold_W = positive_planetary_parameter(power_threshold_W, "power_threshold_W")
    temperatures_K = [positive_planetary_parameter(value, "temperature_table_K entry")
        for value in temperature_table_K]
    table_length = length(temperatures_K)
    if table_length < 2 || table_length != length(efficiency_drive_table) ||
            table_length != length(efficiency_reverse_table)
        throw(ArgumentError("temperature and efficiency tables must have the same length of at least 2"))
    end
    for i in 2:table_length
        if temperatures_K[i] <= temperatures_K[i - 1]
            throw(ArgumentError("temperature_table_K must be strictly increasing"))
        end
    end
    drive_table = Float64[planetary_efficiency_value(value) for value in efficiency_drive_table]
    reverse_table = Float64[planetary_efficiency_value(value) for value in efficiency_reverse_table]
    return GearLoss(friction_model, efficiency_drive, efficiency_reverse, threshold_W,
        temperatures_K, drive_table, reverse_table)
end

function symmetric_gear_loss(friction_model, efficiency, power_threshold_W,
        temperature_table_K, efficiency_table)
    checked_efficiency = planetary_efficiency_value(efficiency)
    return checked_gear_loss(friction_model, checked_efficiency, checked_efficiency,
        power_threshold_W, temperature_table_K, efficiency_table, efficiency_table)
end

function gear_viscous(value, name)
    viscous = mechanism_parameter(value, name)
    if viscous < 0
        throw(ArgumentError("$name must be nonnegative"))
    end
    return viscous
end

function gear_thread_sign(thread_direction)
    if thread_direction ∉ (:right, :left)
        throw(ArgumentError("thread_direction must be right or left"))
    end
    return thread_direction === :right ? 1.0 : -1.0
end

# 구동 방향 효율과 그 역방향 효율을 기하와 마찰 계수에서 구한다.
function gear_geometry_efficiencies(angle_deg, lead_angle_deg, friction_coefficient)
    angle_cosine = cosd(angle_deg)
    lead_tangent = tand(lead_angle_deg)
    friction_times_tangent = friction_coefficient * lead_tangent
    friction_over_tangent = friction_coefficient / lead_tangent
    efficiency_forward = (angle_cosine - friction_times_tangent) / (angle_cosine + friction_over_tangent)
    efficiency_backdrive = (angle_cosine - friction_over_tangent) / (angle_cosine + friction_times_tangent)
    # 스스로 잠기는 나사는 역구동 효율이 음수다: 부하가 돌리려 하면 마찰이 더 커서 구동축도 부하 쪽으로 밀어야 돈다.
    return efficiency_forward, efficiency_backdrive
end

function directional_gear_loss(friction_model, parameterization, efficiency_forward, efficiency_backdrive,
        angle_deg, lead_angle_deg, friction_coefficient, power_threshold_W, temperature_table_K,
        efficiency_forward_table, efficiency_backdrive_table; lowest_geometry_backdrive=0.0)
    if parameterization ∉ (:geometry, :efficiencies)
        throw(ArgumentError("parameterization must be geometry or efficiencies"))
    end
    forward = planetary_efficiency_value(efficiency_forward)
    backdrive = mechanism_parameter(efficiency_backdrive, "backdrive efficiency [1]")
    if backdrive > forward
        throw(ArgumentError("backdrive efficiency must not exceed forward efficiency"))
    end
    checked_angle_deg = positive_planetary_parameter(angle_deg, "pressure or half thread angle [deg]")
    checked_lead_deg = positive_planetary_parameter(lead_angle_deg, "lead_angle_deg")
    if checked_angle_deg >= 90 || checked_lead_deg >= 90
        throw(ArgumentError("gear geometry angles must be less than 90 degrees"))
    end
    friction = positive_planetary_parameter(friction_coefficient, "friction_coefficient")
    if parameterization === :geometry
        geometry_forward, geometry_backdrive = gear_geometry_efficiencies(checked_angle_deg, checked_lead_deg, friction)
        if geometry_forward == 0 || !isfinite(geometry_forward) || !isfinite(geometry_backdrive)
            throw(ArgumentError("geometry efficiencies must be finite and forward efficiency must be nonzero"))
        end
        if friction_model === :constant
            # 스스로 잠기는 웜 기어에서 Simscape는 웜에 토크를 전하지 않고, 이송 나사는 음수 효율을 그대로 쓴다.
            forward, backdrive = geometry_forward, max(geometry_backdrive, lowest_geometry_backdrive)
        end
    end
    # 손실 포트는 기어 또는 너트 쪽이므로 역구동이 η_d다.
    return checked_gear_loss(friction_model, backdrive, forward, power_threshold_W, temperature_table_K,
        efficiency_backdrive_table, efficiency_forward_table)
end

@inline gear_has_heat(gear::LossGear) = gear.loss.friction_model === :temperature
@inline is_linear(gear::LossGear) = gear.loss.friction_model === :none

function gear_port_domains(gear::LossGear, mechanical_domains)
    if gear_has_heat(gear)
        return (mechanical_domains..., Thermal)
    end
    return mechanical_domains
end

function component_guards(gear::LossGear)
    if gear_has_heat(gear)
        return length(gear.loss.temperature_table_K)
    end
    return 0
end

guard_directions(gear::LossGear) = ntuple(_ -> 0, component_guards(gear))

function guards!(guards, gear::LossGear, view, point, mode)
    if gear_has_heat(gear)
        T = across(point, view, length(view.nodes))
        for i in eachindex(gear.loss.temperature_table_K)
            guards[view.guards[i]] = T - gear.loss.temperature_table_K[i]
        end
    end
    return nothing
end

function next_mode(gear::LossGear, mode, guard)
    if guard > component_guards(gear)
        return mode
    elseif mode == guard - 1
        return guard
    elseif mode == guard
        return guard - 1
    end
    return mode
end

function settled_mode(gear::LossGear, view, point, mode)
    if !gear_has_heat(gear)
        return mode
    end
    T = across(point, view, length(view.nodes))
    temperatures_K = gear.loss.temperature_table_K
    tolerance_K = 1e-9 * abs(T)
    lower_K = mode >= 1 ? temperatures_K[mode] - tolerance_K : -Inf
    upper_K = mode < length(temperatures_K) ? temperatures_K[mode + 1] + tolerance_K : Inf
    if lower_K <= T <= upper_K
        return mode
    end
    return searchsortedlast(temperatures_K, T)
end

# 안쪽 모드에서는 사건을 찾는 동안 구간의 직선을 연장한다.
@inline function gear_table_efficiency(temperatures_K, efficiencies, T, mode)
    if mode == 0
        return first(efficiencies), 0.0
    elseif mode == length(temperatures_K)
        return last(efficiencies), 0.0
    end
    slope_per_K = (efficiencies[mode + 1] - efficiencies[mode]) /
        (temperatures_K[mode + 1] - temperatures_K[mode])
    return efficiencies[mode] + slope_per_K * (T - temperatures_K[mode]), slope_per_K
end

@inline function gear_efficiencies(loss, T, mode)
    if loss.friction_model !== :temperature
        return loss.efficiency_drive, loss.efficiency_reverse, 0.0, 0.0
    end
    drive, drive_slope_per_K = gear_table_efficiency(loss.temperature_table_K, loss.efficiency_drive_table, T, mode)
    reverse, reverse_slope_per_K = gear_table_efficiency(loss.temperature_table_K, loss.efficiency_reverse_table, T, mode)
    return drive, reverse, drive_slope_per_K, reverse_slope_per_K
end

# c(x)와 x, T에 대한 미분을 구한다. x = 4 t_L v_rel / p_th다.
@inline function gear_loss_coefficient(loss, mesh_flow, relative_speed, T, mode)
    drive, reverse, drive_slope_per_K, reverse_slope_per_K = gear_efficiencies(loss, T, mode)
    x = 4 * mesh_flow * relative_speed / loss.power_threshold_W
    transition = tanh(x)
    factor = drive * (1 + transition) / 2 + (1 / reverse) * (1 - transition) / 2
    slope_x = (drive - 1 / reverse) / 2 * (1 - transition^2)
    slope_temperature = drive_slope_per_K * (1 + transition) / 2 -
        reverse_slope_per_K / reverse^2 * (1 - transition) / 2
    return factor, slope_x, slope_temperature
end

# R = t_L c(x) − k_L λ와 그 미분을 손실 식에 더한다.
@inline function stamp_gear_loss!(residual, jacobian, loss, view, point, mode,
        mesh_flow, relative_speed, coefficient, multiplier, loss_node, reference_node, heat_port)
    flow_column = view.internals[1]
    row = view.internals[2]
    if loss.friction_model === :none
        add_equation!(residual, view, 2, mesh_flow - multiplier * coefficient)
        add_jacobian!(jacobian, row, flow_column, 1.0)
    else
        thermal = loss.friction_model === :temperature
        T = thermal ? across(point, view, heat_port) : 0.0
        factor, slope_x, slope_temperature = gear_loss_coefficient(loss, mesh_flow, relative_speed, T, mode)
        flow_derivative = factor + mesh_flow * slope_x * 4 * relative_speed / loss.power_threshold_W
        speed_derivative = mesh_flow * slope_x * 4 * mesh_flow / loss.power_threshold_W
        add_equation!(residual, view, 2, mesh_flow * factor - multiplier * coefficient)
        add_jacobian!(jacobian, row, flow_column, flow_derivative)
        add_jacobian!(jacobian, row, loss_node, speed_derivative)
        add_jacobian!(jacobian, row, reference_node, -speed_derivative)
        if thermal
            add_jacobian!(jacobian, row, port_node(view, heat_port), mesh_flow * slope_temperature)
        end
    end
    add_jacobian!(jacobian, row, row, -coefficient)
    return nothing
end

# H의 유입 열은 −Q다. 점성 열의 속도 미분은 블록의 각 축에서 더한다.
@inline function stamp_gear_heat!(residual, jacobian, view, heat_port, loss_node, reference_node,
        mesh_flow, coefficient, multiplier, relative_speed, viscous_heat_W)
    heat_node = port_node(view, heat_port)
    excess_flow = mesh_flow - multiplier * coefficient
    heat_W = excess_flow * relative_speed + viscous_heat_W
    add_flow!(residual, view, heat_port, -heat_W)
    add_jacobian!(jacobian, heat_node, view.internals[1], -relative_speed)
    add_jacobian!(jacobian, heat_node, view.internals[2], coefficient * relative_speed)
    add_jacobian!(jacobian, heat_node, loss_node, -excess_flow)
    add_jacobian!(jacobian, heat_node, reference_node, excess_flow)
    return heat_node
end
