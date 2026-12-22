# 510a 판형 열액체·2상 유체 열교환기. 전열면과 저장 체적의 판 수가 서로 다르다.
function phase_plate_law(component::PlateCondenserEvaporatorTL2P)
    pipe = component.first
    count = component.plate_count
    # 전열판 N장 사이와 양 바깥에 채널 N+1개가 있고 두 유로가 절반씩 쓴다.
    section = pipe.area_m2 * (count + 1) / count
    area = 4 * pipe.area_m2 * pipe.length_m / pipe.hydraulic_diameter_m
    geometry = PlateGeometry(pipe.length_m, section, area, pipe.hydraulic_diameter_m, π / 3)
    return CorrugatedPlate(section; geometry)
end

# 앞의 다섯 상태는 공통 phase_view의 열액체 (p, T출)와 2상 (p, u출, ρ)이다.
# 입구 u [J/kg], T [K]를 따로 적분하고 출구와의 평균으로 저장량을 계산한다.
# 처음부터 포화 돔 안이면 단상 입·출구 평균이 성립하지 않는다.
# 경계 자료가 없는 혼합물은 기존 단일 체적 모델(5상태)을 유지한다.
# 적분을 시작한 뒤에는 배치가 바뀌지 않는다.
function phase_plate_starts_mixed(pipe, values)
    liquid, vapor = two_phase_saturation_energies(pipe.fluid, values[1])
    return liquid < values[2] < vapor
end

function phase_plate_storage(pipe, options)
    settings = exchanger_options(options, :mixed_storage)
    required = (:liquid, :vapor, :liquid_per_kg, :vapor_per_kg)
    if length(settings) != 4 || !all(key -> haskey(settings, key), required)
        throw(ArgumentError("mixed_storage needs liquid, vapor and both sensitivities per kg"))
    end
    liquid = liquid_parameter(settings.liquid, :liquid)
    vapor = liquid_parameter(settings.vapor, :vapor)
    liquid_per_kg = liquid_parameter(settings.liquid_per_kg, :liquid_per_kg)
    vapor_per_kg = liquid_parameter(settings.vapor_per_kg, :vapor_per_kg)
    if min(liquid, vapor, liquid_per_kg, vapor_per_kg) < 0 || liquid + vapor >= 1
        throw(ArgumentError("invalid initial zone fractions or sensitivities"))
    end
    if !phase_plate_starts_mixed(pipe, initial_states(pipe))
        throw(ArgumentError("mixed_storage requires an initial two-phase mixture"))
    end
    return PlateZoneStorage(liquid, vapor, liquid_per_kg, vapor_per_kg)
end

function phase_plate_fractions(storage, mass_change_kg)
    liquid = storage.liquid * exp(-storage.liquid_per_kg * mass_change_kg)
    vapor = storage.vapor * exp(-storage.vapor_per_kg * mass_change_kg)
    mixed = 1 - liquid - vapor
    if !isfinite(mixed) || mixed <= 0
        throw(DomainError(mass_change_kg, "plate zone model outside the mixed range"))
    end
    return (; liquid, mixed, vapor)
end

# ρ*는 구역 체적 가중 표 밀도다. 연속 방정식으로 적분한 ρ와 구분한다.
function phase_plate_zones(fluid, pressure, start, finish, fractions)
    if min(start, finish) <= 0 || max(start, finish) >= 1
        throw(DomainError((start, finish), "plate zone model requires two mixed endpoints"))
    end
    average, share = zone_mixture(fluid, pressure, start, finish)
    liquid_density = 1 / two_phase_specific_volume(fluid, 0.0, pressure)
    vapor_density = 1 / two_phase_specific_volume(fluid, 1.0, pressure)
    density = fractions.liquid * liquid_density + fractions.mixed * average + fractions.vapor * vapor_density
    liquid_share = fractions.liquid + fractions.mixed * share
    return density, liquid_share
end

function phase_plate_initial_density(component)
    pipe = component.second
    values = initial_states(pipe)
    pressure = values[1]
    start = first(two_phase_normalized_energy(pipe.fluid, values[2], pressure))
    fractions = phase_plate_fractions(component.mixed_storage, 0.0)
    return first(phase_plate_zones(pipe.fluid, pressure, start, start, fractions))
end

function component_states(component::PlateCondenserEvaporatorTL2P)
    if !isnothing(component.mixed_storage)
        return 7
    end
    pipe = component.second
    return phase_plate_starts_mixed(pipe, initial_states(pipe)) ? 5 : 7
end

function initial_states(component::PlateCondenserEvaporatorTL2P)
    left = initial_states(component.first)
    right = initial_states(component.second)
    if !isnothing(component.mixed_storage)
        right[3] = phase_plate_initial_density(component)
    elseif phase_plate_starts_mixed(component.second, right)
        return vcat(left, right)
    end
    return vcat(left, right, right[2], left[2])
end

function phase_plate_liquid!(residual, jacobian, pipe, view, point, law, inlet)
    fluid = pipe.fluid
    pressure = state(point, view, 1)
    outlet = state(point, view, 2)
    density = plate_average(tl_density, fluid, pressure, inlet, outlet)
    viscosity = plate_average(tl_dynamic_viscosity, fluid, pressure, inlet, outlet)
    energy = tl_internal_energy(fluid, outlet, pressure).value
    for i in 1:2
        port = 2 * i - 1
        columns = pipe_port_columns(pipe, view, i)
        mass = only(seed_duals((point.z[columns.flow],)))
        power = point.z[columns.energy]
        add_flow!(residual, view, port, mass.value)
        add_flow!(residual, view, port + 1, power)
        add_jacobian!(jacobian, port_node(view, port), columns.flow, 1.0)
        add_jacobian!(jacobian, port_node(view, port + 1), columns.energy, 1.0)
        loss = plate_pressure_drop(law, mass, density, viscosity)
        residual[columns.flow] += across(point, view, port) - pressure - loss.value
        add_jacobian!(jacobian, columns.flow, port_node(view, port), 1.0)
        add_jacobian!(jacobian, columns.flow, columns.flow, -loss.partials[1])
        area = law.ports_m2[i]
        conductance = port_conductance(fluid, area, 3 * sqrt(4 * area / π))
        convection = ConvectionColumns(columns.flow, columns.energy, columns.temperature, 0)
        evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, convection, 1.0,
            mass.value, power, point.z[columns.temperature], energy, columns.energy, columns.temperature, port, port + 1)
    end
    # 판형 전열면적은 저장 단면적과 무관하다. 등가 관의 전도·대류 모델을 그대로 쓴다.
    heat = last(view.internals)
    first_flow = pipe_port_columns(pipe, view, 1).flow
    second_flow = pipe_port_columns(pipe, view, 2).flow
    power, slope_a, slope_b, temp_a, temp_b, wall = pipe_heat_flow(pipe,
        point.z[first_flow], point.z[second_flow], across(point, view, 2), across(point, view, 4),
        across(point, view, 5), pressure, outlet)
    add_flow!(residual, view, 5, point.z[heat])
    add_jacobian!(jacobian, port_node(view, 5), heat, 1.0)
    residual[heat] += point.z[heat] - power
    add_jacobian!(jacobian, heat, heat, 1.0)
    add_jacobian!(jacobian, heat, first_flow, -slope_a)
    add_jacobian!(jacobian, heat, second_flow, -slope_b)
    add_jacobian!(jacobian, heat, port_node(view, 2), -temp_a)
    add_jacobian!(jacobian, heat, port_node(view, 4), -temp_b)
    add_jacobian!(jacobian, heat, port_node(view, 5), -wall)
    return nothing
end

function phase_plate_properties(fluid, pressure, inlet, outlet, fractions=nothing)
    start = first(two_phase_normalized_energy(fluid, inlet, pressure))
    finish = first(two_phase_normalized_energy(fluid, outlet, pressure))
    if !isnothing(fractions)
        density, share = phase_plate_zones(fluid, pressure, start, finish, fractions)
        first_norm = 0.0
        second_norm = 1.0
    elseif 0 < start < 1 && 0 < finish < 1
        density, liquid = zone_mixture(fluid, pressure, start, finish)
        first_norm = 0.0
        second_norm = 1.0
        share = liquid
    else
        density = (1 / two_phase_specific_volume(fluid, start, pressure) +
            1 / two_phase_specific_volume(fluid, finish, pressure)) / 2
        first_norm = start
        second_norm = finish
        share = 0.5
    end
    viscosity = share * zone_viscosity(fluid, first_norm, pressure) +
        (1 - share) * zone_viscosity(fluid, second_norm, pressure)
    first_p, first_u = two_phase_density_slopes(fluid, first_norm, pressure)
    second_p, second_u = two_phase_density_slopes(fluid, second_norm, pressure)
    pressure_slope = share * first_p + (1 - share) * second_p
    energy_slope = share * first_u + (1 - share) * second_u
    return (; density, viscosity, pressure_slope, energy_slope)
end

# 압력 손실과 축적식에 동일한 시점의 구역 비율을 적용한다.
function phase_plate_current(component, law, pressure, inlet, outlet, density)
    fractions = nothing
    if !isnothing(component.mixed_storage)
        volume = law.geometry.flow_area_m2 * law.geometry.length_m
        mass_change = (density - phase_plate_initial_density(component)) * volume
        fractions = phase_plate_fractions(component.mixed_storage, mass_change)
    end
    return phase_plate_properties(component.second.fluid, pressure, inlet, outlet, fractions)
end

function phase_plate_port!(residual, jacobian, pipe, view, point, law, viscosity, i)
    fluid = pipe.fluid
    pressure = state(point, view, 1)
    energy = state(point, view, 2)
    density = state(point, view, 3)
    volume = two_phase_state_volume(fluid, energy, pressure)
    port = 2 * i - 1
    rows = ntuple(j -> pipe_2p_column(view, i, j), 3)
    columns = (port_node(view, port), port_node(view, port + 1), rows...)
    values = (across(point, view, port), across(point, view, port + 1),
        point.z[rows[1]], point.z[rows[2]], point.z[rows[3]])
    node_pressure, node_energy, flow, power, port_energy = seed_duals(values)
    add_flow!(residual, view, port, flow.value)
    add_flow!(residual, view, port + 1, power.value)
    add_jacobian!(jacobian, columns[1], rows[1], 1.0)
    add_jacobian!(jacobian, columns[2], rows[2], 1.0)
    # 포트 운동에너지는 포트 면적을, 마찰은 병렬 채널 단면적과 연속 밀도를 쓴다.
    area = law.ports_m2[i]
    loss = plate_pressure_drop(law, flow, density, viscosity)
    momentum = node_pressure - pressure - loss
    enthalpy = energy + pressure * volume + (flow * volume / area)^2 / 2
    transport = two_phase_port_convection(fluid, area, node_pressure, node_energy, flow, power, enthalpy)
    projection = two_phase_total_enthalpy(fluid, port_energy, node_pressure, flow, area) - enthalpy
    stamp_dual_rows!(residual, jacobian, rows, columns, (momentum, transport, projection))
    return nothing
end

function evaluate!(residual, jacobian, component::PlateCondenserEvaporatorTL2P, view, point, mode)
    left = phase_view(component, view, 1)
    right = phase_view(component, view, 2)
    if length(view.states) == 5
        phase_equations!(residual, jacobian, component.first, left, point, mode)
        phase_equations!(residual, jacobian, component.second, right, point, mode)
    else
        law = phase_plate_law(component)
        phase_plate_liquid!(residual, jacobian, component.first, left, point, law, state(point, view, 7))
        properties = phase_plate_current(component, law, state(point, right, 1),
            state(point, view, 6), state(point, right, 2), state(point, right, 3))
        for i in 1:2
            phase_plate_port!(residual, jacobian, component.second, right, point, law, properties.viscosity, i)
        end
        phase_pipe_heat!(residual, jacobian, component.second, right, point)
    end
    first_wall = last(left.nodes)
    second_wall = last(right.nodes)
    heat = last(view.internals)
    residual[first_wall] += point.z[heat]
    residual[second_wall] -= point.z[heat]
    residual[heat] += point.z[first_wall] - point.z[second_wall] - component.resistance_K_W * point.z[heat]
    add_jacobian!(jacobian, first_wall, heat, 1.0)
    add_jacobian!(jacobian, second_wall, heat, -1.0)
    add_jacobian!(jacobian, heat, first_wall, 1.0)
    add_jacobian!(jacobian, heat, second_wall, -1.0)
    add_jacobian!(jacobian, heat, heat, -component.resistance_K_W)
    return nothing
end

function phase_plate_liquid_rates!(dx, pipe, view, point, volume, inlet_index)
    pressure = state(point, view, 1)
    inlet = point.x[inlet_index]
    outlet = state(point, view, 2)
    first = plate_storage(pipe.fluid, pressure, inlet, volume)
    second = plate_storage(pipe.fluid, pressure, outlet, volume)
    flow_a = pipe_port_flow(pipe, view, point, 1)
    flow_b = pipe_port_flow(pipe, view, point, 2)
    mass_rate = flow_a + flow_b
    flux = point.z[pipe_port_columns(pipe, view, 1).energy] + point.z[pipe_port_columns(pipe, view, 2).energy]
    heat = point.z[last(view.internals)]
    mass = (first.rho + second.rho) * volume / 2
    inlet_capacity = mass * first.cp - first.work
    outlet_capacity = mass * second.cp - second.work
    outflow = min(0.0, flow_a) + min(0.0, flow_b)
    # 입구는 전체 체적의 1/5로 유입을 추종한다. 벽 열은 출구 에너지식에 들어간다.
    inlet_power = 5 * (flux - mass_rate * first.u + outflow * (first.h - second.h))
    outlet_power = flux + heat - mass_rate * second.u
    slope = first.mass_p + second.mass_p - first.mass_t * first.energy_p / inlet_capacity -
        second.mass_t * second.energy_p / outlet_capacity
    if min(inlet_capacity, outlet_capacity, slope) <= 0 || !isfinite(slope)
        throw(DomainError(pressure, "invalid thermal liquid storage in plate exchanger"))
    end
    pressure_rate = (2 * mass_rate - first.mass_t * inlet_power / inlet_capacity -
        second.mass_t * outlet_power / outlet_capacity) / slope
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = (outlet_power - second.energy_p * pressure_rate) / outlet_capacity
    dx[inlet_index] = (inlet_power - first.energy_p * pressure_rate) / inlet_capacity
    return nothing
end

function state_derivatives!(dx, component::PlateCondenserEvaporatorTL2P, view, point, mode)
    left = phase_view(component, view, 1)
    right = phase_view(component, view, 2)
    if length(view.states) == 5
        state_derivatives!(dx, component.first, left, point, mode)
        state_derivatives!(dx, component.second, right, point, mode)
        return nothing
    end
    law = phase_plate_law(component)
    volume = law.geometry.flow_area_m2 * law.geometry.length_m
    phase_plate_liquid_rates!(dx, component.first, left, point, volume, view.states[7])
    pressure = state(point, right, 1)
    outlet = state(point, right, 2)
    density = state(point, right, 3)
    inlet = state(point, view, 6)
    properties = phase_plate_current(component, law, pressure, inlet, outlet, density)
    if min(density, properties.pressure_slope) <= 0 || !isfinite(properties.pressure_slope)
        throw(DomainError(pressure, "invalid two-phase storage in plate exchanger"))
    end
    flow_a = internal(point, right, 1)
    flow_b = internal(point, right, 4)
    power = internal(point, right, 2) + internal(point, right, 5) + internal(point, right, 7)
    mass = density * volume
    density_rate = (flow_a + flow_b) / volume
    outlet_rate = (power - (flow_a + flow_b) * outlet) / mass
    inlet_rate = 5 * (max(flow_a, 0.0) * (across(point, right, 2) - inlet) +
        max(flow_b, 0.0) * (across(point, right, 4) - inlet)) / mass
    # 3구역 관처럼 연속 밀도와 표 밀도 차를 1초 시정수로 보정한다.
    correction = density - properties.density
    pressure_rate = (density_rate + correction - properties.energy_slope * outlet_rate) / properties.pressure_slope
    dx[view.states[3]] = pressure_rate
    dx[view.states[4]] = outlet_rate
    dx[view.states[5]] = density_rate
    dx[view.states[6]] = inlet_rate
    return nothing
end
