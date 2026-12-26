# 부하 의존 손실의 사분면과 표 구간을 고정한 채 잔차와 미분을 계산한다.

default_load_efficiency_matrix() = [0.85 0.8 0.75; 0.95 0.9 0.85; 0.85 0.8 0.7]
is_load_efficiency_model(model) = model === :load_dependent || model === :temperature_load

function Base.:(==)(left::GearLoadEfficiency, right::GearLoadEfficiency)
    return left.no_load_torque_N_m == right.no_load_torque_N_m &&
        left.nominal_output_torque_N_m == right.nominal_output_torque_N_m &&
        left.nominal_efficiency == right.nominal_efficiency &&
        left.speed_threshold_rad_s == right.speed_threshold_rad_s &&
        left.load_table_N_m == right.load_table_N_m &&
        left.efficiency_matrix == right.efficiency_matrix
end

function checked_gear_load_efficiency(model, ratio, no_load_torque_N_m, nominal_output_torque_N_m,
        nominal_efficiency, speed_threshold_rad_s, load_table_N_m, efficiency_matrix, temperature_count)
    idle_torque_N_m = mechanism_parameter(no_load_torque_N_m, "no_load_torque_N_m")
    output_torque_N_m = positive_planetary_parameter(nominal_output_torque_N_m, "nominal_output_torque_N_m")
    efficiency = mechanism_parameter(nominal_efficiency, "nominal_efficiency")
    threshold_rad_s = positive_planetary_parameter(speed_threshold_rad_s, "speed_threshold_rad_s")
    if idle_torque_N_m < 0 || idle_torque_N_m >= output_torque_N_m
        throw(ArgumentError("no_load_torque_N_m must be nonnegative and less than nominal_output_torque_N_m"))
    end
    if efficiency <= 0 || efficiency >= 1
        throw(ArgumentError("nominal_efficiency must be between 0 and 1 (exclusive)"))
    end
    if model === :load_dependent && efficiency >= 1 - ratio * idle_torque_N_m / output_torque_N_m
        throw(ArgumentError("nominal_efficiency must be less than 1 - ratio * no_load_torque_N_m / nominal_output_torque_N_m"))
    end
    loads_N_m = Float64[mechanism_parameter(value, "load_table_N_m entry") for value in load_table_N_m]
    if length(loads_N_m) < 2
        throw(ArgumentError("load_table_N_m must have at least two entries"))
    end
    for i in 2:length(loads_N_m)
        if loads_N_m[i] <= loads_N_m[i - 1]
            throw(ArgumentError("load_table_N_m must be strictly increasing"))
        end
    end
    if !isa(efficiency_matrix, AbstractMatrix) || size(efficiency_matrix, 1) < 2 || size(efficiency_matrix, 2) < 2
        throw(ArgumentError("efficiency_matrix must have at least two rows and two columns"))
    end
    if model === :temperature_load && size(efficiency_matrix) != (temperature_count, length(loads_N_m))
        throw(ArgumentError("efficiency_matrix must match the temperature and load table lengths"))
    end
    efficiencies = Matrix{Float64}(undef, size(efficiency_matrix))
    for (i, value) in enumerate(efficiency_matrix)
        efficiencies[i] = planetary_efficiency_value(value)
    end
    return GearLoadEfficiency(idle_torque_N_m, output_torque_N_m, efficiency, threshold_rad_s, loads_N_m, efficiencies)
end

function gear_loss_for_load_model(model, efficiency, power_threshold_W, temperature_table_K, efficiency_table)
    checked_efficiency = planetary_efficiency_value(efficiency)
    threshold_W = positive_planetary_parameter(power_threshold_W, "power_threshold_W")
    temperatures_K = [positive_planetary_parameter(value, "temperature_table_K entry")
        for value in temperature_table_K]
    if length(temperatures_K) < 2
        throw(ArgumentError("temperature_table_K must have at least two entries"))
    end
    for i in 2:length(temperatures_K)
        if temperatures_K[i] <= temperatures_K[i - 1]
            throw(ArgumentError("temperature_table_K must be strictly increasing"))
        end
    end
    # 새 모델에서 1차원 효율표는 원소만 검사한다.
    efficiencies = Float64[planetary_efficiency_value(value) for value in efficiency_table]
    return GearLoss(model, checked_efficiency, checked_efficiency, threshold_W,
        temperatures_K, efficiencies, copy(efficiencies))
end

@inline function gear_has_heat(gear::SimpleGear)
    model = gear.loss.friction_model
    return model === :temperature || model === :temperature_load
end

initial_mode(gear::SimpleGear) = is_load_efficiency_model(gear.loss.friction_model) ? 3 : 0

function component_guards(gear::SimpleGear)
    model = gear.loss.friction_model
    if model === :temperature_load
        return 2 + length(gear.loss.temperature_table_K) + length(gear.load_efficiency.load_table_N_m)
    elseif model === :load_dependent
        return 2
    end
    return invoke(component_guards, Tuple{LossGear}, gear)
end

# 멈춘 기어의 종동축 토크는 푸는 때마다 1e-33 N·m쯤 달라져 부호가 바뀐다. 정격 토크의 이 비율보다 작으면 0으로 본다.
const GEAR_ROUNDING_TORQUE_RATIO = 1e-20

@inline function gear_follower_torque(gear::SimpleGear, point, view)
    torque_N_m = -gear.signed_ratio * internal(point, view, 2)
    if abs(torque_N_m) <= GEAR_ROUNDING_TORQUE_RATIO * gear.load_efficiency.nominal_output_torque_N_m
        return 0.0
    end
    return torque_N_m
end

"""
    guards!(guards, gear::SimpleGear, view, point, mode)

부하 효율에서는 `ω_F` [rad/s], `−s g λ` [N·m] 순으로 기록한다.
온도·부하 표를 쓰면 `T − T_k` [K], `t_B − L_k` [N·m] 순으로 이어 쓴다.
1차원 온도 효율은 `T − T_k`만 기록한다.
"""
function guards!(guards, gear::SimpleGear, view, point, mode)
    model = gear.loss.friction_model
    if !is_load_efficiency_model(model)
        return invoke(guards!, Tuple{Any, LossGear, Any, Any, Any}, guards, gear, view, point, mode)
    end
    guards[view.guards[1]] = across(point, view, 2)
    guards[view.guards[2]] = gear_follower_torque(gear, point, view)
    if model === :temperature_load
        temperature_K = across(point, view, 3)
        base_torque_N_m = internal(point, view, 1)
        temperatures_K = gear.loss.temperature_table_K
        loads_N_m = gear.load_efficiency.load_table_N_m
        for i in eachindex(temperatures_K)
            guards[view.guards[2 + i]] = temperature_K - temperatures_K[i]
        end
        for i in eachindex(loads_N_m)
            guards[view.guards[2 + length(temperatures_K) + i]] = base_torque_N_m - loads_N_m[i]
        end
    end
    return nothing
end

# 하위 두 비트는 속도와 토크의 양의 부호를, 나머지는 표의 칸을 나타낸다.
@inline function gear_load_intervals(mode, temperature_count)
    cell = mode ÷ 4
    return cell % (temperature_count + 1), cell ÷ (temperature_count + 1)
end

function adjacent_gear_interval(interval, guard)
    if interval == guard - 1
        return guard
    elseif interval == guard
        return guard - 1
    end
    return interval
end

function next_mode(gear::SimpleGear, mode, guard)
    model = gear.loss.friction_model
    if !is_load_efficiency_model(model)
        return invoke(next_mode, Tuple{LossGear, Any, Any}, gear, mode, guard)
    end
    if guard == 1
        return xor(mode, 1)
    elseif guard == 2
        return xor(mode, 2)
    elseif model !== :temperature_load
        return mode
    end
    temperature_count = length(gear.loss.temperature_table_K)
    temperature_interval, load_interval = gear_load_intervals(mode, temperature_count)
    if guard <= 2 + temperature_count
        temperature_interval = adjacent_gear_interval(temperature_interval, guard - 2)
    else
        load_interval = adjacent_gear_interval(load_interval, guard - 2 - temperature_count)
    end
    return mode % 4 + 4 * (temperature_interval + (temperature_count + 1) * load_interval)
end

function settled_gear_load_interval(points, value, interval)
    tolerance = 1e-9 * max(1.0, abs(value))
    lower = interval >= 1 ? points[interval] - tolerance : -Inf
    upper = interval < length(points) ? points[interval + 1] + tolerance : Inf
    if lower <= value <= upper
        return interval
    end
    return searchsortedlast(points, value)
end

function settled_mode(gear::SimpleGear, view, point, mode)
    model = gear.loss.friction_model
    if !is_load_efficiency_model(model)
        return invoke(settled_mode, Tuple{LossGear, Any, Any, Any}, gear, view, point, mode)
    end
    follower_speed_rad_s = across(point, view, 2)
    follower_torque_N_m = gear_follower_torque(gear, point, view)
    positive_speed = follower_speed_rad_s > 0 || (follower_speed_rad_s == 0 && isodd(mode))
    positive_torque = follower_torque_N_m > 0 || (follower_torque_N_m == 0 && isodd(mode ÷ 2))
    quadrant = Int(positive_speed) + 2 * Int(positive_torque)
    if model === :load_dependent
        return quadrant
    end
    temperatures_K = gear.loss.temperature_table_K
    temperature_count = length(temperatures_K)
    temperature_interval, load_interval = gear_load_intervals(mode, temperature_count)
    temperature_interval = settled_gear_load_interval(temperatures_K, across(point, view, 3), temperature_interval)
    load_interval = settled_gear_load_interval(gear.load_efficiency.load_table_N_m,
        internal(point, view, 1), load_interval)
    return quadrant + 4 * (temperature_interval + (temperature_count + 1) * load_interval)
end

# 끝 구간의 기울기는 0이다. 내부 구간은 사건 탐색 중에도 같은 직선을 연장한다.
@inline function gear_load_weights(points, value, interval)
    count = length(points)
    if interval <= 0
        return 1, 1, 0.0, 0.0
    elseif interval >= count
        return count, count, 0.0, 0.0
    end
    span = points[interval + 1] - points[interval]
    return interval, interval + 1, (value - points[interval]) / span, 1 / span
end

@inline function gear_load_table_efficiency(gear, temperature_K, base_torque_N_m, mode)
    temperatures_K = gear.loss.temperature_table_K
    load_efficiency = gear.load_efficiency
    temperature_interval, load_interval = gear_load_intervals(mode, length(temperatures_K))
    low_row, high_row, temperature_weight, temperature_weight_per_K =
        gear_load_weights(temperatures_K, temperature_K, temperature_interval)
    low_column, high_column, load_weight, load_weight_per_N_m =
        gear_load_weights(load_efficiency.load_table_N_m, base_torque_N_m, load_interval)
    efficiencies = load_efficiency.efficiency_matrix

    # 각 부하 열에서 온도로 보간한 뒤, 그 결과를 부하 방향으로 보간한다.
    low_delta = efficiencies[high_row, low_column] - efficiencies[low_row, low_column]
    high_delta = efficiencies[high_row, high_column] - efficiencies[low_row, high_column]
    low_efficiency = efficiencies[low_row, low_column] + temperature_weight * low_delta
    high_efficiency = efficiencies[low_row, high_column] + temperature_weight * high_delta
    efficiency = low_efficiency + load_weight * (high_efficiency - low_efficiency)
    low_derivative_per_K = temperature_weight_per_K * low_delta
    high_derivative_per_K = temperature_weight_per_K * high_delta
    derivative_per_K = low_derivative_per_K + load_weight * (high_derivative_per_K - low_derivative_per_K)
    derivative_per_N_m = load_weight_per_N_m * (high_efficiency - low_efficiency)
    return efficiency, derivative_per_K, derivative_per_N_m
end

function stamp_variable_gear_ports!(residual, jacobian, gear, view, point, base_torque_N_m, multiplier_N_m)
    base_node = port_node(view, 1)
    follower_node = port_node(view, 2)
    torque_column = view.internals[1]
    multiplier_column = view.internals[2]
    base_speed_rad_s = across(point, view, 1)
    follower_speed_rad_s = across(point, view, 2)
    base_viscous = gear.base_viscous_N_m_s_rad
    follower_viscous = gear.follower_viscous_N_m_s_rad
    signed_ratio = gear.signed_ratio

    # 각 축의 맞물림 토크와 점성 흐름을 더한 뒤 속도 제약을 조립한다.
    add_flow!(residual, view, 1, base_torque_N_m + base_viscous * base_speed_rad_s)
    add_flow!(residual, view, 2, -signed_ratio * multiplier_N_m + follower_viscous * follower_speed_rad_s)
    add_jacobian!(jacobian, base_node, torque_column, 1.0)
    add_jacobian!(jacobian, follower_node, multiplier_column, -signed_ratio)
    add_jacobian!(jacobian, base_node, base_node, base_viscous)
    add_jacobian!(jacobian, follower_node, follower_node, follower_viscous)
    add_equation!(residual, view, 1, base_speed_rad_s - signed_ratio * follower_speed_rad_s)
    add_jacobian!(jacobian, torque_column, base_node, 1.0)
    add_jacobian!(jacobian, torque_column, follower_node, -signed_ratio)

    if gear_has_heat(gear)
        # H 포트에서 부품으로 들어오는 열 흐름은 발생 열의 음수다.
        heat_node = port_node(view, 3)
        excess_torque_N_m = base_torque_N_m - multiplier_N_m
        heat_W = excess_torque_N_m * base_speed_rad_s +
            base_viscous * base_speed_rad_s^2 + follower_viscous * follower_speed_rad_s^2
        add_flow!(residual, view, 3, -heat_W)
        add_jacobian!(jacobian, heat_node, torque_column, -base_speed_rad_s)
        add_jacobian!(jacobian, heat_node, multiplier_column, base_speed_rad_s)
        add_jacobian!(jacobian, heat_node, base_node, -(excess_torque_N_m + 2 * base_viscous * base_speed_rad_s))
        add_jacobian!(jacobian, heat_node, follower_node, -2 * follower_viscous * follower_speed_rad_s)
    end
    return nothing
end

function evaluate_gear_load_loss!(residual, jacobian, gear, view, point, mode)
    base_torque_N_m = internal(point, view, 1)
    multiplier_N_m = internal(point, view, 2)
    stamp_variable_gear_ports!(residual, jacobian, gear, view, point, base_torque_N_m, multiplier_N_m)
    follower_speed_rad_s = across(point, view, 2)
    parameters = gear.load_efficiency
    thermal = gear.loss.friction_model === :temperature_load

    # 사분면을 고정하면 a = σ_ω tanh(4ω_F/ω_th)를 0 너머로도 연장할 수 있다.
    speed_sign = isodd(mode) ? 1 : -1
    torque_sign = isodd(mode ÷ 2) ? 1 : -1
    transition = tanh(4 * follower_speed_rad_s / parameters.speed_threshold_rad_s)
    transition_per_rad_s = (1 - transition^2) * 4 / parameters.speed_threshold_rad_s
    speed_factor = speed_sign * transition
    if thermal
        efficiency, efficiency_per_K, efficiency_per_N_m =
            gear_load_table_efficiency(gear, across(point, view, 3), base_torque_N_m, mode)
        output_efficiency = efficiency
        input_efficiency = efficiency
        signed_idle_torque_N_m = 0.0
    else
        idle_load_fraction = abs(gear.signed_ratio) * parameters.no_load_torque_N_m / parameters.nominal_output_torque_N_m
        output_efficiency = 1 / (1 / parameters.nominal_efficiency - idle_load_fraction)
        input_efficiency = parameters.nominal_efficiency + idle_load_fraction
        signed_idle_torque_N_m = sign(gear.signed_ratio) * parameters.no_load_torque_N_m
        efficiency_per_K = 0.0
        efficiency_per_N_m = 0.0
    end

    # F가 동력을 내보내는 분기와 받아들이는 분기의 전달 계수와 기울기다.
    if speed_sign * torque_sign < 0
        factor = 1 / (1 - speed_factor * (1 - output_efficiency))
        factor_per_speed_factor = (1 - output_efficiency) * factor^2
        factor_per_efficiency = -speed_factor * factor^2
    else
        factor = 1 / (1 + speed_factor * (1 / input_efficiency - 1))
        factor_per_speed_factor = -(1 / input_efficiency - 1) * factor^2
        factor_per_efficiency = speed_factor * factor^2 / input_efficiency^2
    end

    # R = t_B − c λ − s τ_i th와 연쇄 법칙으로 구한 편미분을 더한다.
    row = view.internals[2]
    add_equation!(residual, view, 2, base_torque_N_m - factor * multiplier_N_m - signed_idle_torque_N_m * transition)
    add_jacobian!(jacobian, row, view.internals[1], 1.0 - multiplier_N_m * factor_per_efficiency * efficiency_per_N_m)
    add_jacobian!(jacobian, row, row, -factor)
    add_jacobian!(jacobian, row, port_node(view, 2),
        -multiplier_N_m * factor_per_speed_factor * speed_sign * transition_per_rad_s -
        signed_idle_torque_N_m * transition_per_rad_s)
    if thermal
        add_jacobian!(jacobian, row, port_node(view, 3), -multiplier_N_m * factor_per_efficiency * efficiency_per_K)
    end
    return nothing
end
