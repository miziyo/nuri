# 504c 등온 액체와 열액체 탱크. 수면 압력과 각 포트의 수두·동압을 분리한다.
struct LiquidTankShape
    levels_m::Vector{Float64}
    volumes_m3::Vector{Float64}
    heights_m::Vector{Float64}
    areas_m2::Vector{Float64}
    gravity_m_s2::Float64
    minimum_level_m::Float64
    maximum_volume_m3::Float64
    initial_volume_m3::Float64
end

function tank_vector(values, name)
    if !isa(values, AbstractVector) && !isa(values, Tuple)
        throw(ArgumentError("$name must be a vector"))
    end
    return Float64[liquid_parameter(value, name) for value in values]
end

# 마지막 구간 밖도 끝점에서의 단면적으로 선형 연장한다.
@inline function tank_interpolate(axis, values, x)
    i = clamp(searchsortedlast(axis, x), 1, length(axis) - 1)
    fraction = (x - axis[i]) / (axis[i+1] - axis[i])
    return values[i] + fraction * (values[i+1] - values[i])
end

function liquid_tank_shape(; tank_area_m2=1.0, levels_m=nothing, volumes_m3=nothing,
        inlet_heights_m=[0.1], inlet_areas_m2=[0.01], gravity_m_s2=9.81, initial_level_m=5.0,
        level_check=:error, capacity_check=:none, maximum_volume_m3=10.0)
    heights = tank_vector(inlet_heights_m, :inlet_heights_m)
    areas = tank_vector(inlet_areas_m2, :inlet_areas_m2)
    if length(areas) != length(heights) || isempty(areas) || length(areas) > 6
        throw(ArgumentError("provide one to six inlet height and area pairs"))
    end
    if minimum(heights) < 0 || minimum(areas) <= 0
        throw(ArgumentError("inlet heights must be nonnegative and areas positive"))
    end
    if isnothing(levels_m) && isnothing(volumes_m3)
        levels = [0.0, 1.0]
        volumes = [0.0, positive_liquid_parameter(tank_area_m2, :tank_area_m2)]
    else
        levels = tank_vector(levels_m, :levels_m)
        volumes = tank_vector(volumes_m3, :volumes_m3)
        if length(levels) < 2 || length(levels) != length(volumes)
            throw(ArgumentError("level and volume tables require at least two matching entries"))
        end
        if levels[1] != 0 || volumes[1] != 0 || minimum(diff(levels)) <= 0 || minimum(diff(volumes)) <= 0
            throw(ArgumentError("both tank tables must start at zero and increase strictly"))
        end
    end
    gravity = positive_liquid_parameter(gravity_m_s2, :gravity_m_s2)
    start = positive_liquid_parameter(initial_level_m, :initial_level_m)
    volume = tank_interpolate(levels, volumes, start)
    capacity = positive_liquid_parameter(maximum_volume_m3, :maximum_volume_m3)
    liquid_choice(level_check, :level_check, (:none, :error))
    liquid_choice(capacity_check, :capacity_check, (:none, :error))
    lower = level_check === :error ? maximum(heights) : 0.0
    upper = capacity_check === :error ? capacity : Inf
    if !isfinite(volume) || volume <= 0 || start <= lower || volume > upper
        throw(ArgumentError("initial tank level or volume outside configured limits"))
    end
    return LiquidTankShape(levels, volumes, heights, areas, gravity, lower, upper, volume)
end

struct TankSurface
    mode::Symbol
    pressure_Pa::Float64
end

function tank_surface(mode, pressure)
    liquid_choice(mode, :pressure_spec, (:atmospheric, :specified, :variable))
    return TankSurface(mode, positive_liquid_parameter(pressure, :tank_pressure_Pa))
end

@inline function tank_start_pressure(surface, fluid)
    if surface.mode === :atmospheric
        return fluid.atmospheric_pressure_Pa
    end
    return surface.pressure_Pa
end

@inline function tank_surface_pressure(surface, fluid, point, view)
    if surface.mode === :variable
        return input(point, view, 1)
    end
    return tank_start_pressure(surface, fluid)
end

@inline function tank_inventory(shape, mass, density)
    volume = mass / density
    if !isfinite(volume) || volume <= 0 || !isfinite(density) || density <= 0
        throw(DomainError(volume, "tank requires positive liquid volume and density"))
    end
    level = tank_interpolate(shape.volumes_m3, shape.levels_m, volume)
    if !isfinite(level)
        throw(DomainError(level, "nonfinite tank level"))
    end
    return volume, level
end

@inline function tank_level_outputs!(outputs, view, shape, volume, level)
    if level <= shape.minimum_level_m || volume > shape.maximum_volume_m3
        throw(DomainError(level, "tank level below inlet or volume above capacity"))
    end
    outputs[view.outputs[1]] = volume
    outputs[view.outputs[2]] = level
    return nothing
end

# 흐름량은 탱크로 들어오는 방향이 양이다. 유출 때만 입구 가속에 쓰인 동압을 뺀다.
@inline function tank_port!(residual, jacobian, view, point, shape, i, port, column, pressure, density, level)
    flow = point.z[column]
    add_flow!(residual, view, port, flow)
    add_jacobian!(jacobian, port_node(view, port), column, 1.0)
    head = density * shape.gravity_m_s2 * max(level - shape.heights_m[i], 0.0)
    outflow = min(flow, 0.0)
    slope = outflow / (density * shape.areas_m2[i]^2)
    dynamic = outflow * slope / 2
    residual[column] += across(point, view, port) - (pressure + head - dynamic)
    add_jacobian!(jacobian, column, port_node(view, port), 1.0)
    add_jacobian!(jacobian, column, column, slope)
    return nothing
end

"""
    TankIL(; tank_area_m2=1.0, levels_m=nothing, volumes_m3=nothing, initial_level_m=5.0,
        inlet_heights_m=[0.1], inlet_areas_m2=[0.01], gravity_m_s2=9.81, pressure_spec=:atmospheric,
        tank_pressure_Pa=101325, level_check=:error, capacity_check=:none, maximum_volume_m3=10.0)

1~6개 등온 액체 포트 A~F를 연결한다. dm/dt = Σṁᵢ, V = m/ρ(p), L = L(V)이다.
각 포트 압력은 p + ρg max(L − zᵢ, 0) − min(ṁᵢ, 0)²/(2ρAᵢ²) [Pa]이다.
수위·체적 표를 함께 주면 일정 단면적 대신 선형 보간한다. 출력은 V [m³], L [m] 순서다.
수면 압력은 :atmospheric, :specified, :variable 중 하나다. :variable이면 P [Pa]를 입력하고
tank_pressure_Pa에 P의 초깃값을 지정한다. 두 범위 검사는 :error 또는 :none을 받는다.
수위 검사를 끄면 수면 위 포트의 강제 유출은 입구 압력에는 작용하고 저장량에서는 제외된다.
"""
struct TankIL <: Component
    shape::LiquidTankShape
    surface::TankSurface
    fluid::IsothermalLiquidFluid
end

function TankIL(; pressure_spec=:atmospheric, tank_pressure_Pa=101325, kwargs...)
    return TankIL(liquid_tank_shape(; kwargs...), tank_surface(pressure_spec, tank_pressure_Pa),
        DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::TankIL, parameters)
    fluid = parameters[1]
    if tank_start_pressure(component.surface, fluid) < fluid.minimum_pressure_Pa
        throw(ArgumentError("initial tank pressure below liquid range"))
    end
    return TankIL(component.shape, component.surface, fluid)
end

port_domains(component::TankIL) = ntuple(i -> IsothermalLiquid, length(component.shape.areas_m2))
component_states(::TankIL) = 1
component_internals(component::TankIL) = length(component.shape.areas_m2)
component_inputs(component::TankIL) = component.surface.mode === :variable ? 1 : 0
component_outputs(::TankIL) = 2
is_linear(::TankIL) = false
has_state_dependent_coefficients(::TankIL) = true

function initial_states(component::TankIL)
    pressure = tank_start_pressure(component.surface, component.fluid)
    return [component.shape.initial_volume_m3 * liquid_density(component.fluid, pressure)]
end

@inline function tank_liquid_il(component, view, point)
    pressure = tank_surface_pressure(component.surface, component.fluid, point, view)
    if !isfinite(pressure) || pressure < component.fluid.minimum_pressure_Pa
        throw(DomainError(pressure, "tank pressure below liquid range"))
    end
    density = liquid_density(component.fluid, pressure)
    volume, level = tank_inventory(component.shape, state(point, view, 1), density)
    return (; pressure, density, volume, level)
end

function evaluate!(residual, jacobian, component::TankIL, view, point, mode)
    tank = tank_liquid_il(component, view, point)
    for i in eachindex(component.shape.areas_m2)
        tank_port!(residual, jacobian, view, point, component.shape, i, i, view.internals[i],
            tank.pressure, tank.density, tank.level)
    end
    return nothing
end

function state_derivatives!(dx, component::TankIL, view, point, mode)
    tank = tank_liquid_il(component, view, point)
    total = 0.0
    for i in eachindex(component.shape.areas_m2)
        flow = internal(point, view, i)
        if flow < 0 && tank.level < component.shape.heights_m[i]
            continue
        end
        total += flow
    end
    dx[view.states[1]] = total
    return nothing
end

function component_outputs!(outputs, component::TankIL, view, point, mode)
    tank = tank_liquid_il(component, view, point)
    for i in eachindex(component.shape.areas_m2)
        pressure = across(point, view, i)
        if !isfinite(pressure) || pressure < component.fluid.minimum_pressure_Pa
            throw(DomainError(pressure, "tank port pressure below liquid range"))
        end
    end
    return tank_level_outputs!(outputs, view, component.shape, tank.volume, tank.level)
end

"""
    TankTL(; initial_temperature_K=293.15, pressure_spec=:atmospheric, tank_pressure_Pa=101325, kwargs...)

TankIL과 같은 형상·압력 조건에 열액체 포트 1~6개와 마지막 열 포트 H를 사용한다.
dm/dt = Σṁᵢ, (m + m₀) dh/dt = Q + Σ[Φᵢ + ṁᵢ(g(zᵢ − L) − h)]이다.
m₀는 바닥 1 mm에 해당하는 초기 밀도 기준 열용량 보정 질량이다. h = u(T,p) + p/ρ(T,p)로 T를 구한다.
수면 압력의 시간 미분항은 생략한다. 출력은 V [m³], L [m], T [K] 순서다.
가변 압력 입력 P [Pa]의 초깃값은 tank_pressure_Pa와 같아야 한다.
"""
struct TankTL <: Component
    shape::LiquidTankShape
    surface::TankSurface
    chamber::ConstantVolumeChamberTL
    dead_mass_kg::Float64
end

function tank_tl(shape, surface, fluid, temperature)
    pressure = tank_start_pressure(surface, fluid)
    if temperature < fluid.minimum_temperature_K || temperature > fluid.maximum_temperature_K
        throw(ArgumentError("initial tank temperature outside liquid tables"))
    end
    if pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
        throw(ArgumentError("initial tank pressure outside liquid tables"))
    end
    chamber = ConstantVolumeChamberTL(shape.initial_volume_m3, shape.areas_m2, pressure, temperature, fluid)
    # 액체가 줄어도 열용량이 0에 접근하지 않게 한다. 이 질량은 수위나 유량에 더하지 않는다.
    dead_volume = tank_interpolate(shape.levels_m, shape.volumes_m3, 1e-3)
    density = tl_density(fluid, temperature, pressure).value
    return TankTL(shape, surface, chamber, dead_volume * density)
end

function TankTL(; initial_temperature_K=293.15, pressure_spec=:atmospheric, tank_pressure_Pa=101325, kwargs...)
    temperature = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    surface = tank_surface(pressure_spec, tank_pressure_Pa)
    return tank_tl(liquid_tank_shape(; kwargs...), surface, DEFAULT_THERMAL_LIQUID, temperature)
end

function with_domain_parameters(component::TankTL, parameters)
    return tank_tl(component.shape, component.surface, parameters[1], component.chamber.initial_temperature_K)
end

port_domains(component::TankTL) = port_domains(component.chamber)
port_node_suffixes(component::TankTL) = port_node_suffixes(component.chamber)
component_states(::TankTL) = 2
component_internals(component::TankTL) = component_internals(component.chamber)
component_inputs(component::TankTL) = component.surface.mode === :variable ? 1 : 0
component_outputs(::TankTL) = 3
is_linear(::TankTL) = false
has_state_dependent_coefficients(::TankTL) = true
initial_internals(component::TankTL) = initial_internals(component.chamber)

function initial_states(component::TankTL)
    chamber = component.chamber
    temperature = chamber.initial_temperature_K
    density = tl_density(chamber.fluid, temperature, chamber.initial_pressure_Pa).value
    energy = tl_internal_energy(chamber.fluid, temperature, chamber.initial_pressure_Pa).value
    enthalpy = energy + chamber.initial_pressure_Pa / density
    return [component.shape.initial_volume_m3 * density, enthalpy]
end

function limit_newton_step!(component::TankTL, view, point, step)
    return limit_newton_step!(component.chamber, view, point, step)
end

# 같은 물성표의 열역학 관계를 역으로 푼다. Newton 예측이 표를 벗어나면 이분법으로 돌아간다.
function tank_temperature(fluid, pressure, enthalpy, start)
    if !isfinite(enthalpy)
        throw(DomainError(enthalpy, "tank enthalpy must be finite"))
    end
    lower = fluid.minimum_temperature_K
    upper = fluid.maximum_temperature_K
    temperature = start
    for iteration in 1:64
        energy = tl_internal_energy(fluid, temperature, pressure)
        density = tl_density(fluid, temperature, pressure)
        residual = energy.value + pressure / density.value - enthalpy
        slope = energy.slope_T - pressure * density.slope_T / density.value^2
        if !isfinite(slope) || slope <= 0 || !isfinite(residual)
            throw(DomainError(enthalpy, "invalid liquid enthalpy curve"))
        end
        if abs(residual) <= 8 * (eps(abs(enthalpy)) + slope * eps(temperature))
            return temperature, density.value, energy.value
        end
        if residual > 0
            upper = temperature
        else
            lower = temperature
        end
        trial = temperature - residual / slope
        if trial < lower || trial > upper
            trial = (lower + upper) / 2
        end
        if trial == temperature
            break
        end
        temperature = trial
    end
    throw(DomainError(enthalpy, "tank enthalpy outside invertible liquid tables"))
end

@inline function tank_liquid_tl(component, view, point)
    fluid = component.chamber.fluid
    pressure = tank_surface_pressure(component.surface, fluid, point, view)
    enthalpy = state(point, view, 2)
    if !isfinite(pressure) || pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
        throw(DomainError(pressure, "tank pressure outside liquid tables"))
    end
    temperature, density, energy = tank_temperature(fluid, pressure, enthalpy, component.chamber.initial_temperature_K)
    volume, level = tank_inventory(component.shape, state(point, view, 1), density)
    return (; pressure, temperature, density, volume, level, energy, enthalpy)
end

# 한 입구의 미지수는 질량 유량, 에너지 유량, 대류 온도 순서다.
function evaluate!(residual, jacobian, component::TankTL, view, point, mode)
    tank = tank_liquid_tl(component, view, point)
    return tank_thermal_ports!(residual, jacobian, view, point, component.chamber.fluid, component.shape,
        tank, 0, 0)
end

# 504d에서는 가스 포트와 가스용 미지수 뒤에 같은 열액체 포트 식이 이어진다.
function tank_thermal_ports!(residual, jacobian, view, point, fluid, shape, tank, first_port, first_internal)
    for i in eachindex(shape.areas_m2)
        mass_port = first_port + 2 * i - 1
        energy_port = first_port + 2 * i
        mass_col = view.internals[first_internal + 3 * i - 2]
        power_col = view.internals[first_internal + 3 * i - 1]
        temp_col = view.internals[first_internal + 3 * i]
        tank_port!(residual, jacobian, view, point, shape, i, mass_port, mass_col,
            tank.pressure, tank.density, tank.level)
        add_flow!(residual, view, energy_port, point.z[power_col])
        add_jacobian!(jacobian, port_node(view, energy_port), power_col, 1.0)
        columns = ConvectionColumns(mass_col, power_col, temp_col, 0)
        conductance = port_conductance(fluid, shape.areas_m2[i])
        evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, columns, 1.0,
            point.z[mass_col], point.z[power_col], point.z[temp_col], tank.energy,
            power_col, temp_col, mass_port, energy_port)
    end
    wall = first_port + 2 * length(shape.areas_m2) + 1
    heat = view.internals[end]
    add_flow!(residual, view, wall, point.z[heat])
    add_jacobian!(jacobian, port_node(view, wall), heat, 1.0)
    residual[heat] += across(point, view, wall) - tank.temperature
    add_jacobian!(jacobian, heat, port_node(view, wall), 1.0)
    return nothing
end

function state_derivatives!(dx, component::TankTL, view, point, mode)
    tank = tank_liquid_tl(component, view, point)
    shape = component.shape
    mass_rate = 0.0
    power = point.z[view.internals[end]]
    for i in eachindex(shape.areas_m2)
        flow = internal(point, view, 3 * i - 2)
        # 수면 위에 있는 포트의 배출은 저장 질량과 에너지에 넣지 않는다.
        if flow < 0 && tank.level < shape.heights_m[i]
            continue
        end
        elevation = shape.gravity_m_s2 * (shape.heights_m[i] - tank.level)
        mass_rate += flow
        power += internal(point, view, 3 * i - 1) + flow * (elevation - tank.enthalpy)
    end
    dx[view.states[1]] = mass_rate
    dx[view.states[2]] = power / (state(point, view, 1) + component.dead_mass_kg)
    return nothing
end

function component_outputs!(outputs, component::TankTL, view, point, mode)
    tank = tank_liquid_tl(component, view, point)
    fluid = component.chamber.fluid
    for i in eachindex(component.shape.areas_m2)
        pressure = across(point, view, 2 * i - 1)
        if !isfinite(pressure) || pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
            throw(DomainError(pressure, "tank port pressure outside liquid tables"))
        end
    end
    tank_level_outputs!(outputs, view, component.shape, tank.volume, tank.level)
    outputs[view.outputs[3]] = tank.temperature
    return nothing
end

const TANK_KEYS = (tank_area=:tank_area_m2, level_TLU=:levels_m, volume_TLU=:volumes_m3,
    inlet_heights=:inlet_heights_m, inlet_areas=:inlet_areas_m2, g=:gravity_m_s2, level=:initial_level_m,
    pressure_spec=:pressure_spec, tank_pressure=:tank_pressure_Pa, level_check=:level_check,
    capacity_check=:capacity_check, max_capacity=:maximum_volume_m3)

register_network_component!("tank_il", TankIL, TANK_KEYS;
    symbol_keywords=(:pressure_spec, :level_check, :capacity_check))
register_network_component!("tank_tl", TankTL, merge(TANK_KEYS, (T_I=:initial_temperature_K,));
    symbol_keywords=(:pressure_spec, :level_check, :capacity_check))
