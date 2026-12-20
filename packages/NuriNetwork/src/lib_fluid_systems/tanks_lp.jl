# 504f 수면 압력에 수두와 양방향 접속관 손실을 더하는 저압 탱크.
struct LowPressureTank{ConstantHead} <: Component
    connection::ReservoirH
    gravity_m_s2::Float64
    level_m::Float64
    levels_m::Vector{Float64}
    volumes_m3::Vector{Float64}
    extrapolation::Symbol
    pressure_check::Symbol
end

"""
    ConstantHeadTankLP(; pressure_Pa=0, fluid_level_m=1, initial_volume_m3=0.2, ...)

저압 고정 수두 탱크다. 포트 T의 유입 유량 [m³/s]을 적분해 잔량 [m³]을 출력한다.
수두는 잔량과 독립이며 연결관의 압력 손실은 유량의 방향과 크기를 따른다.
"""
const ConstantHeadTankLP = LowPressureTank{true}

"""
    TankLP(; pressure_Pa=0, tank_area_m2=0.8, initial_volume_m3=0.02, minimum_level_m=1e-3, ...)

포트 T에 연결된 탱크의 잔량 [m³]을 출력한다. 단면적 [m²]이나 체적·액면 표에서
수위 [m]를 구한다. 최소 수위는 수두에만 적용한다. pressure_check=:none은 기준 회로 비교용이다.
"""
const TankLP = LowPressureTank{false}

function LowPressureTank{true}(; pressure_Pa=0, fluid_level_m=1, initial_volume_m3=0.2,
        pipe_diameter_m=0.02, loss_coefficient=1.2, gravity_m_s2=9.80665, pressure_check=:error)
    port = ReservoirH(; pressure_Pa, initial_volume_m3, return_diameter_m=pipe_diameter_m, loss_coefficient)
    g = positive_liquid_parameter(gravity_m_s2, :gravity_m_s2)
    level = nonnegative_valve_parameter(fluid_level_m, :fluid_level_m)
    check = liquid_choice(pressure_check, :pressure_check, (:error, :none))
    return ConstantHeadTankLP(port, g, level, Float64[], Float64[], :constant, check)
end

function LowPressureTank{false}(; pressure_Pa=0, tank_area_m2=0.8, initial_volume_m3=0.02,
        levels_m=nothing, volumes_m3=nothing, extrapolation=:linear, minimum_level_m=1e-3,
        pipe_diameter_m=0.02, loss_coefficient=1.2, gravity_m_s2=9.80665, pressure_check=:error)
    port = ReservoirH(; pressure_Pa, initial_volume_m3, return_diameter_m=pipe_diameter_m, loss_coefficient)
    g = positive_liquid_parameter(gravity_m_s2, :gravity_m_s2)
    level = nonnegative_valve_parameter(minimum_level_m, :minimum_level_m)
    check = liquid_choice(pressure_check, :pressure_check, (:error, :none))
    extrapolate = liquid_choice(extrapolation, :extrapolation, (:linear, :constant))
    if isnothing(levels_m) && isnothing(volumes_m3)
        levels = [0.0, 1.0]
        volumes = [0.0, positive_liquid_parameter(tank_area_m2, :tank_area_m2)]
        extrapolate = :linear
    else
        levels = tank_vector(levels_m, :levels_m)
        volumes = tank_vector(volumes_m3, :volumes_m3)
        if length(levels) < 2 || length(levels) != length(volumes)
            throw(ArgumentError("level and volume tables require at least two matching entries"))
        end
        if levels[1] < 0 || volumes[1] < 0 || any(diff(levels) .<= 0) || any(diff(volumes) .<= 0)
            throw(ArgumentError("level and volume coordinates must be nonnegative and strictly increasing"))
        end
    end
    return TankLP(port, g, level, levels, volumes, extrapolate, check)
end

port_domains(::LowPressureTank) = (Hydraulic,)
component_states(::LowPressureTank) = 1
component_internals(::LowPressureTank) = 1
component_outputs(::LowPressureTank) = 1
initial_states(c::LowPressureTank) = initial_states(c.connection)
is_linear(::LowPressureTank) = false

function with_domain_parameters(c::LowPressureTank, ports)
    return typeof(c)(with_domain_parameters(c.connection, ports), c.gravity_m_s2, c.level_m, c.levels_m,
        c.volumes_m3, c.extrapolation, c.pressure_check)
end

tank_level_lp(c::ConstantHeadTankLP, volume) = c.level_m

@inline function tank_level_lp(c::TankLP, volume)
    volumes = c.volumes_m3
    v = c.extrapolation === :constant ? clamp(volume, first(volumes), last(volumes)) : volume
    return max(c.level_m, tank_interpolate(volumes, c.levels_m, v))
end

@inline function evaluate!(residual, jacobian, c::LowPressureTank, view, point, mode)
    volume = state(point, view, 1)
    q = internal(point, view, 1)
    port = c.connection
    head = port.fluid.density_kg_m3 * c.gravity_m_s2 * tank_level_lp(c, volume)
    loss, slope = reservoir_return_loss(port, q)
    add_flow!(residual, view, 1, q)
    add_equation!(residual, view, 1, across(point, view, 1) - port.pressure_Pa - head - loss)
    row = view.internals[1]
    node = port_node(view, 1)
    add_jacobian!(jacobian, node, row, 1.0)
    add_jacobian!(jacobian, row, node, 1.0)
    add_jacobian!(jacobian, row, row, -slope)
    return nothing
end

@inline function state_derivatives!(dx, ::LowPressureTank, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1)
    return nothing
end

function component_outputs!(y, c::LowPressureTank, view, point, mode)
    pressure = across(point, view, 1)
    if !isfinite(pressure) || (c.pressure_check === :error && pressure <= -HYDRAULIC_ATMOSPHERIC_PRESSURE_PA)
        throw(DomainError(pressure, "low-pressure tank requires positive absolute port pressure"))
    end
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

const TANK_LP_KEYS = (press=:pressure_Pa, volume=:initial_volume_m3, pipe_diam=:pipe_diameter_m,
    loss_coeff=:loss_coefficient, g=:gravity_m_s2, pressure_check=:pressure_check)
register_network_component!("constant_head_tank_lp", ConstantHeadTankLP,
    merge(TANK_LP_KEYS, (fluid_level=:fluid_level_m,)); symbol_keywords=(:pressure_check,))
register_network_component!("tank_lp", TankLP,
    merge(TANK_LP_KEYS, (tank_area=:tank_area_m2, fluid_level_tab=:levels_m, fluid_volume_tab=:volumes_m3,
        min_level=:minimum_level_m, extrap_method=:extrapolation)); symbol_keywords=(:pressure_check, :extrapolation))
