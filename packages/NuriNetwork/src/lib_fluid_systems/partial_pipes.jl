# 501h 위쪽 A의 연결 수위 신호와 아래쪽 B의 질량 유량으로 관의 액면을 계산한다.
struct PartialLiquidGeometry
    length_m::Float64
    area_m2::Float64
    hydraulic_diameter_m::Float64
    drop_m::Float64
    initial_level_m::Float64
    gravity_m_s2::Float64
    effective_length_m::Float64
    roughness_term::Float64
    laminar_reynolds::Float64
    turbulent_reynolds::Float64
    shape_factor::Float64
    level_check::Symbol
    reference_pressure_Pa::Union{Nothing, Float64}
end

function PartialLiquidGeometry(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1128,
        drop_m=5, initial_level_m=drop_m, gravity_m_s2=9.81, added_length_m=1,
        roughness_m=15e-6, laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64,
        level_check=:error, reference_pressure_Pa=nothing)
    pipe_length = positive_liquid_parameter(length_m, :length_m)
    drop = positive_liquid_parameter(drop_m, :drop_m)
    initial = nonnegative_valve_parameter(initial_level_m, :initial_level_m)
    if drop > pipe_length || initial > drop
        throw(ArgumentError("initial_level_m <= drop_m <= length_m is required"))
    end
    gravity = positive_liquid_parameter(gravity_m_s2, :gravity_m_s2)
    check = liquid_choice(level_check, :level_check, (:none, :error))
    tube = HydraulicResistiveTube(; cross_section=:noncircular, area_m2, hydraulic_diameter_m, shape_factor,
        length_m=pipe_length, added_length_m, roughness_m, laminar_reynolds, turbulent_reynolds)
    reference = isnothing(reference_pressure_Pa) ? nothing :
        positive_liquid_parameter(reference_pressure_Pa, :reference_pressure_Pa)
    return PartialLiquidGeometry(pipe_length, tube.area_m2, tube.hydraulic_diameter_m, drop, initial, gravity,
        tube.effective_length_m, tube.roughness_term, tube.laminar_reynolds, tube.turbulent_reynolds,
        tube.shape_factor, check, reference)
end

"""
    PartiallyFilledPipeIL(; length_m=5, drop_m=5, initial_level_m=drop_m, area_m2=0.01, ...)

부분 충전 등온 액체 관이다. 입력 AL [m]이 양수이면 A가 잠겨 있어야 한다.
수위 l [m]의 변화율은 dl/dt = (ṁ_A + ṁ_B) Δz/(ρ A L)이다. Δz는 A에서 B까지의 낙차다.
시변 압력에는 reference_pressure_Pa = (p_A(0)+p_B(0))/2 [Pa]를 준다. 생략하면 현재의 평균 압력을 쓴다.
포트는 위에서부터 A, B 순이고 두 유량은 모두 관으로 유입될 때 양수다. 출력은 l이다.
"""
struct PartiallyFilledPipeIL <: Component
    geometry::PartialLiquidGeometry
    fluid::IsothermalLiquidFluid
end

PartiallyFilledPipeIL(; kwargs...) = PartiallyFilledPipeIL(PartialLiquidGeometry(; kwargs...), DEFAULT_ISOTHERMAL_LIQUID)
with_domain_parameters(c::PartiallyFilledPipeIL, ports) = PartiallyFilledPipeIL(c.geometry, ports[1])
port_domains(::PartiallyFilledPipeIL) = (IsothermalLiquid, IsothermalLiquid)
component_states(::PartiallyFilledPipeIL) = 1
component_internals(::PartiallyFilledPipeIL) = 2
initial_states(c::PartiallyFilledPipeIL) = [c.geometry.initial_level_m]

"""
    PartiallyFilledPipeTL(; initial_temperature_K=293.15, length_m=5, drop_m=5, initial_level_m=drop_m, ...)

부분 충전 열액체 관이다. A, B의 유입 질량 유량 ṁ [kg/s]과 에너지 유량 Φ [W]로
수위 l [m], 온도 T [K]와 열팽창에 따른 압력 변화 dπ = α β dT [Pa]를 적분한다.
M cᵥ dT/dt = ΣΦ − h Σṁ − ṁ_B g l 이다. 위쪽이 노출되어 막히면 Φ_A를 합에서 뺀다.
시변 압력의 수두 기준에는 reference_pressure_Pa = (p_A(0)+p_B(0))/2 [Pa]를 준다. 생략하면 현재의 평균 압력을 쓴다.
연결 수위 AL [m]을 입력받고 B로부터의 액면 높이 [m]를 출력한다. 공기 역학과 관성은 제외한다.
"""
struct PartiallyFilledPipeTL <: Component
    geometry::PartialLiquidGeometry
    initial_temperature_K::Float64
    fluid::ThermalLiquidFluid
end

function PartiallyFilledPipeTL(; initial_temperature_K=293.15, kwargs...)
    temperature = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    return PartiallyFilledPipeTL(PartialLiquidGeometry(; kwargs...), temperature, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(c::PartiallyFilledPipeTL, ports)
    fluid = ports[1]
    if c.initial_temperature_K < fluid.minimum_temperature_K || c.initial_temperature_K > fluid.maximum_temperature_K
        throw(ArgumentError("initial pipe temperature outside fluid tables"))
    end
    return PartiallyFilledPipeTL(c.geometry, c.initial_temperature_K, fluid)
end

port_domains(::PartiallyFilledPipeTL) = TL_TWO_PORTS
port_node_suffixes(::PartiallyFilledPipeTL) = TL_TWO_PORT_SUFFIXES
component_states(::PartiallyFilledPipeTL) = 3
component_internals(::PartiallyFilledPipeTL) = 7
initial_states(c::PartiallyFilledPipeTL) = [c.geometry.initial_level_m, c.initial_temperature_K, 0.0]

function initial_internals(c::PartiallyFilledPipeTL)
    temperature = c.initial_temperature_K
    energy = tl_internal_energy(c.fluid, temperature, c.fluid.atmospheric_pressure_Pa).value
    # ṁ_A, ṁ_B, Φ_A, Φ_B, T_cA, T_cB, u_I.
    return [0.0, 0.0, 0.0, 0.0, temperature, temperature, energy]
end

function limit_newton_step!(c::PartiallyFilledPipeTL, view, point, step)
    clip_port_temperature_steps!(step, view, 2)
    for i in (5, 6)
        clip_newton_step!(step, view.internals[i], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    clip_newton_step!(step, view.internals[7], thermal_liquid_energy_step_limit(c.fluid))
    return nothing
end

const PartialLiquidPipe = Union{PartiallyFilledPipeIL, PartiallyFilledPipeTL}
component_inputs(::PartialLiquidPipe) = 1
component_outputs(::PartialLiquidPipe) = 1
is_linear(::PartialLiquidPipe) = false
has_state_dependent_coefficients(::PartialLiquidPipe) = true

# 젖은 길이가 1%보다 짧아져도 저항은 1% 길이의 값을 유지한다. 수두에는 실제 수위를 쓴다.
@inline function partial_loss(geometry, flow, density, viscosity, level)
    area = geometry.area_m2
    diameter = geometry.hydraulic_diameter_m
    length = geometry.effective_length_m * max(level / geometry.drop_m, 0.01)
    laminar = viscosity * geometry.shape_factor * length * flow / (2 * density * area * diameter^2)
    reynolds = abs(flow) * diameter / (area * viscosity)
    if reynolds <= geometry.laminar_reynolds
        return laminar
    end
    factor = 1 / (1.8 * log(6.9 / reynolds + geometry.roughness_term) / log(10.0))^2
    turbulent = factor * length * flow * abs(flow) / (2 * density * diameter * area^2)
    if reynolds >= geometry.turbulent_reynolds
        return turbulent
    end
    fraction = (reynolds - geometry.laminar_reynolds) / (geometry.turbulent_reynolds - geometry.laminar_reynolds)
    weight = fraction^2 * (3 - 2 * fraction)
    return laminar + weight * (turbulent - laminar)
end

@inline function partial_reference_pressure(geometry, pressure)
    if isnothing(geometry.reference_pressure_Pa)
        return pressure
    end
    return zero(pressure) + geometry.reference_pressure_Pa
end

@inline function partial_mass!(residual, jacobian, c, view, point)
    geometry = c.geometry
    level = clamp(state(point, view, 1), 0.0, geometry.drop_m)
    upstream = input(point, view, 1)
    if !isfinite(upstream)
        throw(DomainError(upstream, "connected liquid level must be finite"))
    end
    if iszero(point.t) && upstream > 0 && geometry.initial_level_m < geometry.drop_m
        throw(DomainError(upstream, "a submerged inlet requires an initially full pipe"))
    end
    second = c isa PartiallyFilledPipeIL ? 2 : 3
    pa, pb, ma, mb = seed_duals((across(point, view, 1), across(point, view, second),
        internal(point, view, 1), internal(point, view, 2)))
    pressure = (pa + pb) / 2
    reference = partial_reference_pressure(geometry, pressure)
    fluid = c.fluid
    if c isa PartiallyFilledPipeIL
        # 수두는 기준 압력의 밀도, 마찰은 두 포트 밀도의 평균으로 계산한다.
        density = liquid_density_dual(fluid, reference)
        friction_density = (liquid_density_dual(fluid, pa) + liquid_density_dual(fluid, pb)) / 2
        viscosity = fluid.kinematic_viscosity_m2_s * friction_density
    else
        temperature = state(point, view, 2) + zero(pressure)
        density = tl_valid_property_dual(tl_density, fluid, reference + state(point, view, 3), temperature)
        friction_density = tl_valid_property_dual(tl_density, fluid, pressure, temperature)
        viscosity = tl_valid_property_dual(tl_dynamic_viscosity, fluid, pressure, temperature)
    end
    available = pa - pb + density * (geometry.gravity_m_s2 * level)
    full = level >= geometry.drop_m
    through = upstream > 0 || (full && available < 0)
    balance = through ? ma + mb : ma
    if level <= 0 && available > 0 && upstream <= 0
        resistance = mb
    else
        resistance = available + partial_loss(geometry, mb, friction_density, viscosity, level)
    end
    rows = (view.internals[1], view.internals[2])
    columns = (port_node(view, 1), port_node(view, second), rows...)
    stamp_dual_rows!(residual, jacobian, rows, columns, (balance, resistance))
    for (i, port) in enumerate((1, second))
        add_flow!(residual, view, port, internal(point, view, i))
        add_jacobian!(jacobian, port_node(view, port), view.internals[i], 1.0)
    end
    return pressure.value
end

@inline function evaluate!(residual, jacobian, c::PartiallyFilledPipeIL, view, point, mode)
    partial_mass!(residual, jacobian, c, view, point)
    return nothing
end

function evaluate!(residual, jacobian, c::PartiallyFilledPipeTL, view, point, mode)
    pressure = partial_mass!(residual, jacobian, c, view, point)
    rows = view.internals
    inner = internal(point, view, 7)
    # 각 포트에서 관 중심까지의 열전도 길이는 L/2다. u_I는 두 포트가 공유한다.
    conductance = port_conductance(c.fluid, c.geometry.area_m2, c.geometry.length_m / 2)
    for i in 1:2
        port = 2 * i
        power = internal(point, view, i + 2)
        add_flow!(residual, view, port, power)
        add_jacobian!(jacobian, port_node(view, port), rows[i+2], 1.0)
        columns = ConvectionColumns(rows[i], rows[i+2], rows[i+4], rows[7])
        evaluate_port_convection!(residual, jacobian, c.fluid, conductance, view, point, columns, 1.0,
            internal(point, view, i), power, internal(point, view, i + 4), inner,
            rows[i+2], rows[i+4], port - 1, port)
    end
    energy = tl_internal_energy(c.fluid, state(point, view, 2), pressure)
    residual[rows[7]] += inner - energy.value
    add_jacobian!(jacobian, rows[7], rows[7], 1.0)
    for port in (1, 3)
        add_jacobian!(jacobian, rows[7], port_node(view, port), -energy.slope_p / 2)
    end
    return nothing
end

@inline function partial_height_rate!(dx, geometry, view, point, density)
    inflow = internal(point, view, 1) + internal(point, view, 2)
    dx[view.states[1]] = inflow * geometry.drop_m / (density * geometry.area_m2 * geometry.length_m)
    return inflow
end

function state_derivatives!(dx, c::PartiallyFilledPipeIL, view, point, mode)
    pressure = (across(point, view, 1) + across(point, view, 2)) / 2
    reference = partial_reference_pressure(c.geometry, pressure)
    partial_height_rate!(dx, c.geometry, view, point, liquid_density(c.fluid, reference))
    return nothing
end

function state_derivatives!(dx, c::PartiallyFilledPipeTL, view, point, mode)
    geometry = c.geometry
    fluid = c.fluid
    pressure = (across(point, view, 1) + across(point, view, 3)) / 2
    temperature = state(point, view, 2)
    level = clamp(state(point, view, 1), 0.0, geometry.drop_m)
    # 실제 수두 밀도의 열 변화는 dπ = α β dT를 적분한다. 마찰 물성은 평균 압력에서 구한다.
    effective = partial_reference_pressure(geometry, pressure) + state(point, view, 3)
    density = tl_density(fluid, temperature, effective).value
    inflow = partial_height_rate!(dx, geometry, view, point, density)
    # 온도식에만 열용량을 더한다. 완전 충전 체적의 0.01%이고 수위 변화율에는 포함하지 않는다.
    mass = density * geometry.area_m2 * geometry.length_m * (level / geometry.drop_m + 1e-4)
    enthalpy = tl_internal_energy(fluid, temperature, effective).value + across(point, view, 1) / density
    expansion = tl_expansion(fluid, temperature, effective).value
    modulus = tl_bulk_modulus(fluid, temperature, effective).value
    cp = tl_specific_heat(fluid, temperature, effective).value
    cv = cp - temperature * expansion^2 * modulus / density
    if !isfinite(cv) || cv <= 0
        throw(DomainError(cv, "specific heat at constant volume must be positive"))
    end
    power = internal(point, view, 4) - internal(point, view, 2) * geometry.gravity_m_s2 * level
    if input(point, view, 1) > 0 || (level >= geometry.drop_m && internal(point, view, 2) > 0)
        power += internal(point, view, 3)
    end
    power -= enthalpy * inflow
    rate = power / (mass * cv)
    dx[view.states[2]] = rate
    dx[view.states[3]] = expansion * modulus * rate
    return nothing
end

function component_outputs!(outputs, c::PartialLiquidPipe, view, point, mode)
    level = state(point, view, 1)
    if !isfinite(level) || (c.geometry.level_check === :error && level <= 0)
        throw(DomainError(level, "partially filled pipe has reached the empty level"))
    end
    minimum_pressure = c.fluid.minimum_pressure_Pa
    maximum_pressure = c isa PartiallyFilledPipeTL ? c.fluid.maximum_pressure_Pa : Inf
    pa = across(point, view, 1)
    pb = across(point, view, c isa PartiallyFilledPipeIL ? 2 : 3)
    reference = partial_reference_pressure(c.geometry, (pa + pb) / 2)
    effective = c isa PartiallyFilledPipeTL ? reference + state(point, view, 3) : reference
    for pressure in (pa, pb, effective)
        if !isfinite(pressure) || pressure < minimum_pressure || pressure > maximum_pressure
            throw(DomainError(pressure, "partially filled pipe pressure outside fluid bounds"))
        end
    end
    if c isa PartiallyFilledPipeTL
        temperature = state(point, view, 2)
        if !isfinite(temperature) || temperature < c.fluid.minimum_temperature_K || temperature > c.fluid.maximum_temperature_K
            throw(DomainError(temperature, "liquid temperature outside fluid tables"))
        end
    end
    outputs[view.outputs[1]] = clamp(level, 0.0, c.geometry.drop_m)
    return nothing
end

const PARTIAL_LIQUID_KEYS = (length=:length_m, area=:area_m2, Dh=:hydraulic_diameter_m,
    elevation_drop=:drop_m, level_init=:initial_level_m, g=:gravity_m_s2,
    length_add=:added_length_m, roughness=:roughness_m, Re_lam=:laminar_reynolds,
    Re_tur=:turbulent_reynolds, shape_factor=:shape_factor, level_check=:level_check,
    reference_pressure=:reference_pressure_Pa)
register_network_component!("partially_filled_pipe_il", PartiallyFilledPipeIL, PARTIAL_LIQUID_KEYS;
    symbol_keywords=(:level_check,))
register_network_component!("partially_filled_pipe_tl", PartiallyFilledPipeTL, (; PARTIAL_LIQUID_KEYS..., T0=:initial_temperature_K);
    symbol_keywords=(:level_check,))
