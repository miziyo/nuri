# 유성 기어 한 쌍의 운동학 제약, 토크와 손실 열을 조립한다.

"""
    PlanetaryMesh(; kind, ratio, friction_model=:none, efficiency=0.98,
        power_threshold_W=0.001, viscous_N_m_s_rad=0,
        temperature_table_K=[280, 300, 320], efficiency_table=[0.95, 0.9, 0.85])

회전 포트 (C, X, Y)의 유입 토크 [N·m]는 t_C = −t_X − t_Y를 만족한다.
각속도 [rad/s]의 제약과 손실 토크 Trq [N·m]를 더하는 식은 종류에 따라 다르다.

- `:sun_planet` (C, P, S): ω_S + g ω_P − (1 + g) ω_C = 0, t_S = t_P/g + Trq.
- `:ring_planet` (C, P, R): g ω_R − ω_P − (g − 1) ω_C = 0, t_P = −t_R/g + Trq.
- `:planet_planet` (C, Po, Pi): ω_Po + ω_Pi/g − (1 + g) ω_C/g = 0, t_Pi = t_Po/g + Trq.

비 g는 무차원이다. 손실 쪽 토크 t_L과 운반대에 대한 상대 속도 w에 대해
Trq = t_L ((1 − η²) tanh(4 t_L w/p_th) + 2η − η² − 1)/(2η)다.
점성 토크 μw는 손실 쪽에 더하고 C에서 뺀다. `:none`이면 Trq = 0이다.
`:temperature`이면 네 번째 포트 H의 온도 [K]에서 효율 η를 표로 보간하고
H로 Q = Trq w + μw² [W]를 내보낸다.
"""
struct PlanetaryMesh <: Component
    kind::Symbol
    ratio::Float64
    friction_model::Symbol
    efficiency::Float64
    power_threshold_W::Float64
    viscous_N_m_s_rad::Float64
    temperature_table_K::Vector{Float64}
    efficiency_table::Vector{Float64}

    function PlanetaryMesh(; kind, ratio, friction_model=:none, efficiency=0.98,
            power_threshold_W=0.001, viscous_N_m_s_rad=0,
            temperature_table_K=[280, 300, 320], efficiency_table=[0.95, 0.9, 0.85])
        if kind ∉ (:sun_planet, :ring_planet, :planet_planet)
            throw(ArgumentError("unknown planetary mesh kind $kind"))
        end
        if friction_model ∉ (:none, :constant, :temperature)
            throw(ArgumentError("unknown planetary mesh friction model $friction_model"))
        end
        checked_ratio = positive_planetary_parameter(ratio, "ratio")
        if kind === :ring_planet && checked_ratio <= 1
            throw(ArgumentError("ring-planet ratio must be greater than 1"))
        end
        checked_efficiency = planetary_efficiency_value(efficiency)
        threshold_W = positive_planetary_parameter(power_threshold_W, "power_threshold_W")
        viscous = Float64(viscous_N_m_s_rad)
        if !isfinite(viscous) || viscous < 0
            throw(ArgumentError("viscous_N_m_s_rad must be finite and nonnegative"))
        end
        if length(temperature_table_K) < 2 || length(temperature_table_K) != length(efficiency_table)
            throw(ArgumentError("temperature and efficiency tables must have the same length of at least 2"))
        end
        temperatures_K = [positive_planetary_parameter(value, "temperature_table_K entry")
            for value in temperature_table_K]
        for i in 2:length(temperatures_K)
            if temperatures_K[i] <= temperatures_K[i - 1]
                throw(ArgumentError("temperature_table_K must be strictly increasing"))
            end
        end
        efficiencies = [planetary_efficiency_value(value) for value in efficiency_table]
        return new(kind, checked_ratio, friction_model, checked_efficiency, threshold_W, viscous,
            temperatures_K, efficiencies)
    end
end

function positive_planetary_parameter(value, name)
    number = Float64(value)
    if !isfinite(number) || number <= 0
        throw(ArgumentError("$name must be finite and positive"))
    end
    return number
end

function planetary_efficiency_value(value)
    efficiency = positive_planetary_parameter(value, "efficiency")
    if efficiency > 1
        throw(ArgumentError("efficiency must be at most 1"))
    end
    return efficiency
end

function planetary_port_domains(rotational_count, has_thermal_port)
    rotational_domains = ntuple(_ -> MechanicalRotational, rotational_count)
    if has_thermal_port
        return (rotational_domains..., Thermal)
    end
    return rotational_domains
end

port_domains(mesh::PlanetaryMesh) = planetary_port_domains(3, mesh.friction_model === :temperature)
component_internals(::PlanetaryMesh) = 2
is_linear(mesh::PlanetaryMesh) = mesh.friction_model === :none

function component_guards(mesh::PlanetaryMesh)
    if mesh.friction_model === :temperature
        return length(mesh.temperature_table_K)
    end
    return 0
end

guard_directions(mesh::PlanetaryMesh) = ntuple(_ -> 0, component_guards(mesh))

function guards!(g, mesh::PlanetaryMesh, view, point, mode)
    if mesh.friction_model === :temperature
        T = across(point, view, 4)
        for i in eachindex(mesh.temperature_table_K)
            g[view.guards[i]] = T - mesh.temperature_table_K[i]
        end
    end
    return nothing
end

function next_mode(mesh::PlanetaryMesh, mode, guard)
    if guard > component_guards(mesh)
        return mode
    elseif mode == guard - 1
        return guard
    elseif mode == guard
        return guard - 1
    end
    return mode
end

function settled_mode(mesh::PlanetaryMesh, view, point, mode)
    if mesh.friction_model !== :temperature
        return mode
    end
    T = across(point, view, 4)
    temperatures_K = mesh.temperature_table_K
    tolerance_K = 1e-9 * abs(T)
    lower_K = mode >= 1 ? temperatures_K[mode] - tolerance_K : -Inf
    upper_K = mode < length(temperatures_K) ? temperatures_K[mode + 1] + tolerance_K : Inf
    if lower_K <= T <= upper_K
        return mode
    end
    return searchsortedlast(temperatures_K, T)
end

# 사건을 찾는 동안에는 현재 구간의 직선을 구간 밖까지 연장한다.
@inline function planetary_efficiency(mesh::PlanetaryMesh, T, mode)
    if mesh.friction_model !== :temperature
        return mesh.efficiency, 0.0
    end
    temperatures_K = mesh.temperature_table_K
    efficiencies = mesh.efficiency_table
    if mode == 0
        return first(efficiencies), 0.0
    elseif mode == length(temperatures_K)
        return last(efficiencies), 0.0
    end
    slope_per_K = (efficiencies[mode + 1] - efficiencies[mode]) /
        (temperatures_K[mode + 1] - temperatures_K[mode])
    return efficiencies[mode] + slope_per_K * (T - temperatures_K[mode]), slope_per_K
end

# Trq = t_L k(x, η), x = 4 t_L w/p_th를 미분한다.
@inline function planetary_loss(torque_N_m, speed_rad_s, efficiency, threshold_W)
    x = 4 * torque_N_m * speed_rad_s / threshold_W
    transition = tanh(x)
    # 2η − η² − 1 = −(1 − η)²로 써서 η가 1에 가까울 때 상쇄를 줄인다.
    inefficiency = 1 - efficiency
    k = inefficiency * ((1 + efficiency) * transition - inefficiency) / (2 * efficiency)
    slope_x = inefficiency * (1 + efficiency) / (2 * efficiency) * (1 - transition^2)
    slope_efficiency = transition * (-1 / (2 * efficiency^2) - 0.5) +
        (-0.5 + 1 / (2 * efficiency^2))
    loss_N_m = torque_N_m * k
    loss_torque = k + torque_N_m * slope_x * 4 * speed_rad_s / threshold_W
    loss_speed = torque_N_m * slope_x * 4 * torque_N_m / threshold_W
    return loss_N_m, loss_torque, loss_speed, torque_N_m * slope_efficiency
end

function evaluate!(F, jacobian, mesh::PlanetaryMesh, view, point, mode)
    carrier_node = port_node(view, 1)
    x_node = port_node(view, 2)
    y_node = port_node(view, 3)
    x_column = view.internals[1]
    y_column = view.internals[2]
    carrier_speed_rad_s = across(point, view, 1)
    x_speed_rad_s = across(point, view, 2)
    y_speed_rad_s = across(point, view, 3)
    x_torque_N_m = internal(point, view, 1)
    y_torque_N_m = internal(point, view, 2)
    g = mesh.ratio

    # 점성과 맞물림 손실은 같은 마디와 운반대 사이에서 생긴다.
    loss_on_y = mesh.kind !== :ring_planet
    loss_port = loss_on_y ? 3 : 2
    loss_node = loss_on_y ? y_node : x_node
    loss_column = loss_on_y ? y_column : x_column
    other_column = loss_on_y ? x_column : y_column
    loss_side_torque_N_m = loss_on_y ? y_torque_N_m : x_torque_N_m
    other_torque_N_m = loss_on_y ? x_torque_N_m : y_torque_N_m
    w = (loss_on_y ? y_speed_rad_s : x_speed_rad_s) - carrier_speed_rad_s
    viscous = mesh.viscous_N_m_s_rad
    damping_torque_N_m = viscous * w

    # 운반대에는 X와 Y로 들어간 토크의 합을 반대 부호로 더한다.
    add_flow!(F, view, 2, x_torque_N_m + (loss_on_y ? 0.0 : damping_torque_N_m))
    add_flow!(F, view, 3, y_torque_N_m + (loss_on_y ? damping_torque_N_m : 0.0))
    add_flow!(F, view, 1, -x_torque_N_m - y_torque_N_m - damping_torque_N_m)
    stamp_internal_flow!(jacobian, view, 2, 1, 1, 1.0)
    stamp_internal_flow!(jacobian, view, 3, 1, 2, 1.0)
    stamp_conductance!(jacobian, view, loss_port, 1, viscous)

    # 첫 번째 내부 식은 각속도 제약이다.
    if mesh.kind === :sun_planet
        add_equation!(F, view, 1, y_speed_rad_s + g * x_speed_rad_s - (1 + g) * carrier_speed_rad_s)
        add_jacobian!(jacobian, x_column, y_node, 1.0)
        add_jacobian!(jacobian, x_column, x_node, g)
        add_jacobian!(jacobian, x_column, carrier_node, -(1 + g))
    elseif mesh.kind === :ring_planet
        add_equation!(F, view, 1, g * y_speed_rad_s - x_speed_rad_s - (g - 1) * carrier_speed_rad_s)
        add_jacobian!(jacobian, x_column, y_node, g)
        add_jacobian!(jacobian, x_column, x_node, -1.0)
        add_jacobian!(jacobian, x_column, carrier_node, -(g - 1))
    else
        add_equation!(F, view, 1, x_speed_rad_s + y_speed_rad_s / g - (1 + g) / g * carrier_speed_rad_s)
        add_jacobian!(jacobian, x_column, x_node, 1.0)
        add_jacobian!(jacobian, x_column, y_node, 1 / g)
        add_jacobian!(jacobian, x_column, carrier_node, -(1 + g) / g)
    end

    # 두 번째 내부 식은 손실 토크를 포함한 두 맞물림 토크의 관계다.
    loss_N_m = 0.0
    loss_torque = 0.0
    loss_speed = 0.0
    loss_temperature = 0.0
    has_thermal_port = mesh.friction_model === :temperature
    if mesh.friction_model !== :none
        T = has_thermal_port ? across(point, view, 4) : 0.0
        efficiency, slope_per_K = planetary_efficiency(mesh, T, mode)
        loss_N_m, loss_torque, loss_speed, loss_efficiency =
            planetary_loss(loss_side_torque_N_m, w, efficiency, mesh.power_threshold_W)
        loss_temperature = loss_efficiency * slope_per_K
    end
    other_coefficient = loss_on_y ? -1 / g : 1 / g
    add_equation!(F, view, 2, loss_side_torque_N_m + other_coefficient * other_torque_N_m - loss_N_m)
    add_jacobian!(jacobian, y_column, loss_column, 1 - loss_torque)
    add_jacobian!(jacobian, y_column, other_column, other_coefficient)
    if mesh.friction_model !== :none
        add_jacobian!(jacobian, y_column, loss_node, -loss_speed)
        add_jacobian!(jacobian, y_column, carrier_node, loss_speed)
    end

    # 열 포트에서 부품으로 들어가는 흐름은 Q = Trq w + μw²의 음수다.
    if has_thermal_port
        thermal_node = port_node(view, 4)
        add_jacobian!(jacobian, y_column, thermal_node, -loss_temperature)
        add_flow!(F, view, 4, -(loss_N_m + damping_torque_N_m) * w)
        heat_speed = loss_speed * w + loss_N_m + 2 * viscous * w
        add_jacobian!(jacobian, thermal_node, loss_column, -loss_torque * w)
        add_jacobian!(jacobian, thermal_node, loss_node, -heat_speed)
        add_jacobian!(jacobian, thermal_node, carrier_node, heat_speed)
        add_jacobian!(jacobian, thermal_node, thermal_node, -loss_temperature * w)
    end
    return nothing
end
