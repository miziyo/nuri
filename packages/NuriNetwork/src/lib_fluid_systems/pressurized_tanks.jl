# 504d 액체가 기체를 밀어내는 밀폐 탱크. 자유 표면에서 두 상의 압력이 같다.
struct PressurizedTank{Liquid} <: Component
    gas::ConstantVolumeChamberG
    liquid::Liquid
    total_volume_m3::Float64
    dead_gas_mass_kg::Float64
end

"""
    TankGIL(; total_volume_m3=10.0, gas_areas_m2=[0.01, 0.01], initial_pressure_Pa=101325,
        initial_gas_temperature_K=293.15, kwargs...)

두 기체 포트 A1, B1, 기체 열 포트 H1, 등온 액체 포트 A2~F2 순으로 연결한다.
TankIL의 형상 인수와 용량 검사를 쓴다. 액체 입구는 반드시 잠겨야 한다. 액체량 Vₗ = mₗ/ρₗ(p) [m³]와 수위 [m]를 출력한다.
Vg + Vₗ = Vₜ, pVg = mg ZRTg, dmg/dt = Σṁg와 (mg + mg₀)cᵥṪg = ΣΦg + Qg − ug Σṁg + p V̇ₗ를 푼다.
기본 적용 범위는 두 상의 체적이 양수이고 액체 입구가 잠긴 완전 기체 계통이다.
"""
const TankGIL = PressurizedTank{TankIL}

"""
    TankGTL(; total_volume_m3=10.0, gas_areas_m2=[0.01, 0.01], initial_pressure_Pa=101325,
        initial_gas_temperature_K=293.15, initial_temperature_K=293.15, kwargs...)

기체 포트 A1, B1, 기체 열 포트 H1, 열액체 포트 A2~F2, 열액체 열 포트 H2 순으로 연결한다.
공통 압력 p와 Vg + Vₗ = Vₜ 조건 아래 두 상의 질량·에너지를 보존한다.
V̇ₗ = Σṁₗ/ρₗ + Vₗ(αṪₗ − ṗ/β)이고 열교환은 각 열 포트에서 정한다.
잠긴 입구에 대해 TankIL의 형상 인수를 받으며 액체 체적 [m³], 수위 [m]를 출력한다. 기체는 완전 기체다.
"""
const TankGTL = PressurizedTank{TankTL}

function pressurized_tank(gas, liquid, total)
    pressure = gas.initial_pressure_Pa
    temperature = gas.initial_temperature_K
    fluid = gas.gas
    if pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
        throw(ArgumentError("initial gas pressure outside the gas range"))
    end
    if temperature < fluid.minimum_temperature_K || temperature > fluid.maximum_temperature_K
        throw(ArgumentError("initial gas temperature outside the gas range"))
    end
    shape = liquid.shape
    dead_volume = tank_interpolate(shape.levels_m, shape.volumes_m3, 1e-3)
    dead_mass = gas_density(fluid, temperature, pressure) * dead_volume
    return PressurizedTank(gas, liquid, total, dead_mass)
end

function pressurized_tank(liquid, total_volume_m3, gas_areas_m2, initial_gas_temperature_K)
    total = positive_liquid_parameter(total_volume_m3, :total_volume_m3)
    if isfinite(liquid.shape.maximum_volume_m3) && liquid.shape.maximum_volume_m3 > total
        throw(ArgumentError("liquid capacity cannot exceed total tank volume"))
    end
    gas_volume = total - liquid.shape.initial_volume_m3
    if gas_volume <= 0
        throw(ArgumentError("initial liquid volume must leave room for gas"))
    end
    areas = tank_vector(gas_areas_m2, :gas_areas_m2)
    if length(areas) != 2
        throw(ArgumentError("two gas port areas are required"))
    end
    gas = ConstantVolumeChamberG(; volume_m3=gas_volume, port_count=2, area_A_m2=areas[1], area_B_m2=areas[2],
        initial_pressure_Pa=liquid.surface.pressure_Pa, initial_temperature_K=initial_gas_temperature_K)
    return pressurized_tank(gas, liquid, total)
end

function pressurized_shape(; level_check=:error, kwargs...)
    # 가압 탱크에서는 두 상을 분리하기 위해 항상 잠긴 액체 포트를 사용한다.
    liquid_choice(level_check, :level_check, (:error,))
    return liquid_tank_shape(; level_check=:error, kwargs...)
end

function TankGIL(; total_volume_m3=10.0, gas_areas_m2=[0.01, 0.01], initial_pressure_Pa=101325,
        initial_gas_temperature_K=293.15, kwargs...)
    shape = pressurized_shape(; kwargs...)
    liquid = TankIL(shape, tank_surface(:specified, initial_pressure_Pa), DEFAULT_ISOTHERMAL_LIQUID)
    return pressurized_tank(liquid, total_volume_m3, gas_areas_m2, initial_gas_temperature_K)
end

function TankGTL(; total_volume_m3=10.0, gas_areas_m2=[0.01, 0.01], initial_pressure_Pa=101325,
        initial_gas_temperature_K=293.15, initial_temperature_K=293.15, kwargs...)
    shape = pressurized_shape(; kwargs...)
    surface = tank_surface(:specified, initial_pressure_Pa)
    temperature = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    liquid = tank_tl(shape, surface, DEFAULT_THERMAL_LIQUID, temperature)
    return pressurized_tank(liquid, total_volume_m3, gas_areas_m2, initial_gas_temperature_K)
end

function with_domain_parameters(component::PressurizedTank, parameters)
    gas = with_domain_parameters(component.gas, parameters)
    liquid = with_domain_parameters(component.liquid, (parameters[6],))
    return pressurized_tank(gas, liquid, component.total_volume_m3)
end

function port_domains(component::PressurizedTank)
    return (port_domains(component.gas)..., port_domains(component.liquid)...)
end

function port_node_suffixes(component::PressurizedTank)
    return (port_node_suffixes(component.gas)..., port_node_suffixes(component.liquid)...)
end

component_internals(component::PressurizedTank) = 7 + component_internals(component.liquid)
component_states(::TankGIL) = 3
component_states(::TankGTL) = 4
component_outputs(::PressurizedTank) = 2
is_linear(::PressurizedTank) = false
has_state_dependent_coefficients(::PressurizedTank) = true

function initial_states(component::TankGIL)
    return [initial_states(component.gas); initial_states(component.liquid)]
end

function initial_states(component::TankGTL)
    gas = component.gas
    liquid = component.liquid.chamber
    density = tl_density(liquid.fluid, liquid.initial_temperature_K, gas.initial_pressure_Pa).value
    mass = density * component.liquid.shape.initial_volume_m3
    return [gas.initial_pressure_Pa, gas.initial_temperature_K, mass, liquid.initial_temperature_K]
end

function initial_internals(component::PressurizedTank)
    return [initial_internals(component.gas); initial_internals(component.liquid)]
end

# 기체실의 압력·온도는 상태 1, 2이고 기체 보존식의 앞 일곱 미지수는 고정 체적실과 같다.
@inline function tank_gas_view(view)
    first_col = first(view.internals)
    return LocalView(view.nodes, first_col:(first_col+6), view.states, 1:0, 1:0, 1:0)
end

function limit_newton_step!(component::TankGIL, view, point, step)
    return limit_newton_step!(component.gas, tank_gas_view(view), point, step)
end

function limit_newton_step!(component::TankGTL, view, point, step)
    limit_newton_step!(component.gas, tank_gas_view(view), point, step)
    for i in eachindex(component.liquid.shape.areas_m2)
        clip_newton_step!(step, port_node(view, 5 + 2 * i), TL_NEWTON_TEMPERATURE_STEP_K)
        clip_newton_step!(step, view.internals[7 + 3 * i], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

@inline function pressurized_inventory(component, density, mass)
    volume, level = tank_inventory(component.liquid.shape, mass, density)
    if volume >= component.total_volume_m3
        throw(DomainError(volume, "pressurized tank has no gas space"))
    end
    return volume, level
end

@inline function tank_gas_pressure(component, view, point)
    gas = component.gas.gas
    temperature = state(point, view, 2)
    pressure = state(point, view, 1)
    if !isfinite(pressure) || pressure < gas.minimum_pressure_Pa || pressure > gas.maximum_pressure_Pa
        throw(DomainError(pressure, "tank pressure outside gas range"))
    end
    if !isfinite(temperature) || temperature < gas.minimum_temperature_K || temperature > gas.maximum_temperature_K
        throw(DomainError(temperature, "tank temperature outside gas range"))
    end
    return pressure
end

@inline function pressurized_liquid(component::TankGIL, view, point)
    pressure = tank_gas_pressure(component, view, point)
    fluid = component.liquid.fluid
    if !isfinite(pressure) || pressure < fluid.minimum_pressure_Pa
        throw(DomainError(pressure, "tank pressure below isothermal liquid range"))
    end
    density = liquid_density(fluid, pressure)
    volume, level = pressurized_inventory(component, density, state(point, view, 3))
    return (; pressure, density, volume, level)
end

@inline function pressurized_liquid(component::TankGTL, view, point)
    pressure = tank_gas_pressure(component, view, point)
    temperature = state(point, view, 4)
    fluid = component.liquid.chamber.fluid
    if !isfinite(pressure) || pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
        throw(DomainError(pressure, "tank pressure outside thermal liquid range"))
    end
    if !isfinite(temperature) || temperature < fluid.minimum_temperature_K || temperature > fluid.maximum_temperature_K
        throw(DomainError(temperature, "tank temperature outside thermal liquid range"))
    end
    density = tl_density(fluid, temperature, pressure).value
    volume, level = pressurized_inventory(component, density, state(point, view, 3))
    energy = tl_internal_energy(fluid, temperature, pressure).value
    return (; pressure, temperature, density, volume, level, energy)
end

function evaluate!(residual, jacobian, component::TankGIL, view, point, mode)
    tank = pressurized_liquid(component, view, point)
    evaluate!(residual, jacobian, component.gas, tank_gas_view(view), point, mode)
    shape = component.liquid.shape
    for i in eachindex(shape.areas_m2)
        tank_port!(residual, jacobian, view, point, shape, i, 5 + i, view.internals[7+i],
            tank.pressure, tank.density, tank.level)
    end
    return nothing
end

function evaluate!(residual, jacobian, component::TankGTL, view, point, mode)
    tank = pressurized_liquid(component, view, point)
    evaluate!(residual, jacobian, component.gas, tank_gas_view(view), point, mode)
    return tank_thermal_ports!(residual, jacobian, view, point, component.liquid.chamber.fluid,
        component.liquid.shape, tank, 5, 7)
end

# 기체의 압력 변화율은 기체 유입과 가열에 의한 항에 액체 팽창 속도에 비례하는 항을 더한 값이다.
@inline function pressurized_rates(component, view, point, tank, volume_source, compliance)
    gas = component.gas.gas
    pressure = tank.pressure
    temperature = state(point, view, 2)
    gas_volume = component.total_volume_m3 - tank.volume
    gas_mass = gas_density(gas, temperature, pressure) * gas_volume
    gas_flow = internal(point, view, 1) + internal(point, view, 4)
    power = internal(point, view, 2) + internal(point, view, 5) + internal(point, view, 7)
    gas_constant = specific_gas_constant(gas.model)
    heat_capacity = (gas_mass + component.dead_gas_mass_kg) * (gas.model.specific_heat_J_kgK - gas_constant)
    internal_energy = gas_enthalpy(gas, temperature) - gas_constant * temperature
    heating = (power - internal_energy * gas_flow) / heat_capacity
    free_rate = pressure * (gas_flow / gas_mass + heating / temperature)
    stiffness = pressure * (1 / gas_volume + pressure / (heat_capacity * temperature))

    # V̇ₗ = S − C ṗ를 기체식 ṗ = a + b V̇ₗ에 대입해 공통 압력의 시간 미분을 구한다.
    divisor = 1 + stiffness * compliance
    if !isfinite(divisor) || divisor <= 0
        throw(DomainError(divisor, "invalid pressurized tank compliance"))
    end
    pressure_rate = (free_rate + stiffness * volume_source) / divisor
    volume_rate = volume_source - compliance * pressure_rate
    temperature_rate = heating + pressure * volume_rate / heat_capacity
    return pressure_rate, temperature_rate
end

function state_derivatives!(dx, component::TankGIL, view, point, mode)
    tank = pressurized_liquid(component, view, point)
    mass_rate = 0.0
    for i in eachindex(component.liquid.shape.areas_m2)
        mass_rate += internal(point, view, 7 + i)
    end
    slope = liquid_density_slope(component.liquid.fluid, tank.pressure)
    compliance = tank.volume * slope / tank.density
    pressure_rate, gas_rate = pressurized_rates(component, view, point, tank, mass_rate / tank.density, compliance)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = gas_rate
    dx[view.states[3]] = mass_rate
    return nothing
end

function state_derivatives!(dx, component::TankGTL, view, point, mode)
    tank = pressurized_liquid(component, view, point)
    shape = component.liquid.shape
    fluid = component.liquid.chamber.fluid
    pressure = tank.pressure
    temperature = tank.temperature
    density = tank.density
    enthalpy = tank.energy + pressure / density
    expansion = tl_expansion(fluid, temperature, pressure).value
    bulk = tl_bulk_modulus(fluid, temperature, pressure).value
    specific_heat = tl_specific_heat(fluid, temperature, pressure).value
    mass_rate = 0.0
    power = point.z[view.internals[end]]
    for i in eachindex(shape.areas_m2)
        flow = internal(point, view, 7 + 3 * i - 2)
        elevation = shape.gravity_m_s2 * (shape.heights_m[i] - tank.level)
        power += internal(point, view, 7 + 3 * i - 1) + flow * (elevation - enthalpy)
        mass_rate += flow
    end

    # 액체 에너지식에서 hₗ dmₗ/dt를 뺀다. 작은 보정 질량은 열저장에는 들어가고
    # 실제 액체량과 경계가 밀어낸 체적에는 들어가지 않는다.
    added = component.liquid.dead_mass_kg
    capacity = state(point, view, 3) * specific_heat + added * (specific_heat - pressure * expansion / density)
    if !isfinite(capacity) || capacity <= 0
        throw(DomainError(capacity, "invalid tank liquid heat capacity"))
    end
    thermal_rate = power / capacity
    thermal_work = temperature * expansion
    coupling = (tank.volume * thermal_work + added * (thermal_work - pressure / bulk) / density) / capacity
    volume_source = mass_rate / density + tank.volume * expansion * thermal_rate
    compliance = tank.volume * (1 / bulk - expansion * coupling)
    pressure_rate, gas_rate = pressurized_rates(component, view, point, tank, volume_source, compliance)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = gas_rate
    dx[view.states[3]] = mass_rate
    dx[view.states[4]] = thermal_rate + coupling * pressure_rate
    return nothing
end

function check_liquid_tank_ports(component::TankGIL, view, point)
    minimum_pressure = component.liquid.fluid.minimum_pressure_Pa
    for i in eachindex(component.liquid.shape.areas_m2)
        pressure = across(point, view, 5 + i)
        if !isfinite(pressure) || pressure < minimum_pressure
            throw(DomainError(pressure, "tank inlet pressure below liquid range"))
        end
    end
    return nothing
end

function check_liquid_tank_ports(component::TankGTL, view, point)
    fluid = component.liquid.chamber.fluid
    for i in eachindex(component.liquid.shape.areas_m2)
        pressure = across(point, view, 5 + 2 * i - 1)
        if !isfinite(pressure) || pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
            throw(DomainError(pressure, "tank inlet pressure outside liquid tables"))
        end
    end
    return nothing
end

function component_outputs!(outputs, component::PressurizedTank, view, point, mode)
    tank = pressurized_liquid(component, view, point)
    check_liquid_tank_ports(component, view, point)
    return tank_level_outputs!(outputs, view, component.liquid.shape, tank.volume, tank.level)
end

const PRESSURIZED_TANK_KEYS = (volume_total=:total_volume_m3, inlet_areas_A1B1=:gas_areas_m2,
    p_gas=:initial_pressure_Pa, T_gas=:initial_gas_temperature_K,
    tank_area=:tank_area_m2, level_TLU=:levels_m, volume_TLU=:volumes_m3, level=:initial_level_m,
    inlet_heights=:inlet_heights_m, inlet_areas=:inlet_areas_m2, g=:gravity_m_s2, level_check=:level_check,
    capacity_check=:capacity_check, max_liquid_capacity=:maximum_volume_m3)

register_network_component!("tank_g_il", TankGIL, PRESSURIZED_TANK_KEYS;
    symbol_keywords=(:level_check, :capacity_check))
register_network_component!("tank_g_tl", TankGTL, merge(PRESSURIZED_TANK_KEYS, (T_liquid=:initial_temperature_K,));
    symbol_keywords=(:level_check, :capacity_check))
