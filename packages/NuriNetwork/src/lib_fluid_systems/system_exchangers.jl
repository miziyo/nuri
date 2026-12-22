# 508c 정격 운전점에서 손실계수와 열전달 크기를 구하는 열교환기.
# 각 유로를 네 체적으로 나누고 이웃한 두 체적 사이에서 다른 유체와 열을 교환한다.
struct RatedStream
    areas_m2::NTuple{2,Float64}
    volume_m3::Float64
    mass_kg_s::Float64
    inlet_Pa::Float64
    drop_Pa::Float64
    inlet_K::Float64
    coefficients::NTuple{3,Float64}
    compatible::Bool
    pressure_Pa::Union{Nothing,Float64}
    temperature_K::Union{Nothing,Float64}
end

struct RatedChannel{F}
    spec::RatedStream
    fluid::F
    loss::Float64
    geometry_m::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    profile_K::Vector{Float64}
end

struct RatedWall
    arrangement::Symbol
    power_W::Float64
    outlet_K::Union{Nothing,Float64}
    capacity_J_K::Float64
    initial_K::Union{Nothing,Float64}
    profile_K::Vector{Float64}
end

const RatedGas = RatedChannel{GasProperties}
const RatedLiquid = RatedChannel{ThermalLiquidFluid}
const RatedMachine = FlowHeatExchanger{A,B,RatedWall} where {A<:RatedChannel,B<:RatedChannel}

"""
    SystemLevelHeatExchangerGG(; side_1=(), side_2=(), power_W=1000, arrangement=:counter, ...)

기체 두 유로의 정격 질량 유량과 열전달률로 전열 면적과 손실을 정한다.
기본 모델은 포트 에너지를 보존하고, `:simscape_r2026a`는 저유량과 유출 엔탈피를 맞춘다.
양의 정격 열전달률 [W]은 첫 유로의 냉각이다. 각 구간은 Q = UA (T벽 − T유체)를 따른다.
A1, B1, A2, B2에 연결하며 출력은 각 유체가 받는 열 [W]이다.
"""
const SystemLevelHeatExchangerGG = FlowHeatExchanger{RatedGas,RatedGas,RatedWall}

"""
    SystemLevelHeatExchangerTLTL(; side_1=(), side_2=(), power_W=1000, arrangement=:counter, ...)

두 열액체의 정격 열전달률 Q = ṁ (h입구 − h출구) [W]로 열교환기를 정한다.
입력은 SI 단위다. 포트는 A1, B1, A2, B2 순서이며 두 유체가 받는 열유량 [W]을 출력한다.
"""
const SystemLevelHeatExchangerTLTL = FlowHeatExchanger{RatedLiquid,RatedLiquid,RatedWall}

"""
    SystemLevelHeatExchangerTLG(; side_1=(), side_2=(), power_W=1000, arrangement=:counter, ...)

열액체와 기체 사이의 정격 성능으로 열교환기를 정한다.
역류·병류는 세 구간, 교차류는 3×3 구간에서 Q = UA (T벽 − T유체)를 계산한다.
열액체 A1, B1과 기체 A2, B2에 연결하며 출력은 각 유체가 받는 열 [W]이다.
"""
const SystemLevelHeatExchangerTLG = FlowHeatExchanger{RatedLiquid,RatedGas,RatedWall}

rated_fluid(::Type{RatedGas}) = DEFAULT_GAS
rated_fluid(::Type{RatedLiquid}) = DEFAULT_THERMAL_LIQUID

function rated_stream(gas, first_side, compatible; area_a_m2=0.01, area_b_m2=0.01,
        volume_m3=gas ? 0.1 : 0.001, nominal_mass_kg_s=0.1, nominal_inlet_Pa=101325,
        nominal_drop_Pa=gas ? 1000 : 10000, nominal_inlet_K=first_side ? 333.15 : 293.15,
        coefficients=(0.023,0.8,0.33), initial_pressure_Pa=nothing, initial_temperature_K=nothing)
    areas = (positive_area_parameter(area_a_m2, :area_a_m2), positive_area_parameter(area_b_m2, :area_b_m2))
    volume = positive_liquid_parameter(volume_m3, :volume_m3)
    flow = positive_liquid_parameter(nominal_mass_kg_s, :nominal_mass_kg_s)
    pin = positive_liquid_parameter(nominal_inlet_Pa, :nominal_inlet_Pa)
    drop = positive_liquid_parameter(nominal_drop_Pa, :nominal_drop_Pa)
    tin = positive_thermal_parameter(nominal_inlet_K, :nominal_inlet_K)
    if drop >= pin
        throw(ArgumentError("nominal pressure loss must be smaller than the inlet pressure"))
    end
    if length(coefficients) != 3
        throw(ArgumentError("three coefficients are required for the Nusselt correlation"))
    end
    factors = ntuple(i -> positive_liquid_parameter(coefficients[i], :coefficients), 3)
    pressure = isnothing(initial_pressure_Pa) ? nothing : positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    temp = isnothing(initial_temperature_K) ? nothing : positive_thermal_parameter(initial_temperature_K, :initial_temperature_K)
    return RatedStream(areas, volume, flow, pin, drop, tin, factors, compatible, pressure, temp)
end

@inline function rated_limits(fluid, temp, pressure)
    if !isfinite(temp) || temp < fluid.minimum_temperature_K || temp > fluid.maximum_temperature_K
        throw(DomainError(temp, "temperature outside the system-level exchanger fluid range"))
    end
    if !isfinite(pressure) || pressure < fluid.minimum_pressure_Pa || pressure > fluid.maximum_pressure_Pa
        throw(DomainError(pressure, "pressure outside the system-level exchanger fluid range"))
    end
end

# 부분 미분은 단위 체적당 질량과 고정 질량의 내부 에너지 변화에 쓴다.
@inline function rated_state(gas::GasProperties, temp, pressure)
    rated_limits(gas, temp, pressure)
    rho = gas_density(gas, temp, pressure)
    cp = gas_specific_heat(gas)
    viscosity = gas_dynamic_viscosity(gas)
    conductivity = gas_conductivity(gas)
    prandtl = cp * viscosity / conductivity
    enthalpy = gas_enthalpy(gas, temp)
    energy = enthalpy - pressure/rho
    return (; temp, rho, cp, viscosity, conductivity, prandtl, enthalpy, energy,
        mass_p=rho/pressure, mass_t=-rho/temp, energy_p=0.0, work=pressure/temp)
end

@inline function rated_state(fluid::ThermalLiquidFluid, temp, pressure)
    rated_limits(fluid, temp, pressure)
    data = plate_storage(fluid, pressure, temp, 1.0)
    viscosity = tl_dynamic_viscosity(fluid, temp, pressure).value
    conductivity = tl_conductivity(fluid, temp, pressure).value
    prandtl = tl_prandtl(fluid, temp, pressure).value
    return (; temp, data.rho, data.cp, viscosity, conductivity, prandtl, enthalpy=data.h,
        energy=data.u, data.mass_p, data.mass_t, data.energy_p, data.work)
end

# 문서의 압력 손실 문턱은 정격의 약 1e-4이다. R2026a의 저유량 수치는 1e-3과 일치한다.
@inline rated_threshold(spec) = (spec.compatible ? 1e-3 : 1e-4) * spec.mass_kg_s
@inline rated_area(spec) = sum(spec.areas_m2) / 2
@inline rated_pressure(spec) = spec.inlet_Pa - spec.drop_Pa/2

# Nu = a Re^b Pr^c. 완전 발달 층류 Nu = 3.66에서의 유량으로 원점을 매끄럽게 잇는다.
@inline function rated_correlation(spec, left, right)
    factor, exponent, power = spec.coefficients
    mu = (left.viscosity + right.viscosity) / 2
    pr = (left.prandtl + right.prandtl) / 2
    conductivity = (left.conductivity + right.conductivity) / 2
    scale = sqrt(4 / (π * rated_area(spec))) / mu
    coeff = factor * pr^power
    threshold = (3.66/coeff)^(1/exponent) / scale
    return (; threshold, conductivity, coeff, scale, exponent)
end

@inline function rated_film(spec, left, right, mass)
    law = rated_correlation(spec, left, right)
    return law.conductivity * law.coeff * (hypot(mass, law.threshold) * law.scale)^law.exponent
end

# 유량이 작아지면 열을 양쪽 체적에 나눈다. 영유량에서는 절반씩, 문턱 밖에서는 하류로 보낸다.
@inline function rated_downstream(mass, threshold)
    fraction = clamp(mass/threshold, -1.0, 1.0)
    return 0.5 + fraction*(0.75-0.25*fraction^2)
end

function rated_temperature(fluid, pressure, target, guess)
    # 정격 입구의 엔탈피와 구간 열량으로부터 내부 압력의 온도를 역산한다.
    lower = fluid.minimum_temperature_K
    upper = fluid.maximum_temperature_K
    temp = guess
    for _ in 1:50
        data = rated_state(fluid, temp, pressure)
        error = data.enthalpy - target
        if abs(error) <= 5e-13 * max(abs(target),1e4)
            return data
        end
        if error > 0
            upper = temp
        else
            lower = temp
        end
        next = temp - error/data.cp
        if next <= lower || next >= upper
            next = (lower + upper)/2
        end
        if !isfinite(next) || next == temp
            break
        end
        temp = next
    end
    throw(ArgumentError("nominal enthalpy cannot be reached inside the fluid range"))
end

@inline rated_paths(arrangement) = arrangement === :cross ? 3 : 1

# 구간 번호는 첫 유로의 행, 열 순서다. 교차류의 두 번째 유로는 열을 따라 흐른다.
@inline function rated_indices(index, second_side, paths)
    row, col = divrem(index-1, 3)
    if second_side && paths == 3
        row, col = col, row
    end
    return 4*row + col + 1, col + 1
end

function rated_profile(spec, fluid, second_side, arrangement, powers)
    paths = rated_paths(arrangement)
    reverse_flow = second_side && arrangement === :counter
    pressure = rated_pressure(spec)
    inlet = rated_state(fluid, spec.inlet_K, spec.inlet_Pa)
    entry = rated_temperature(fluid, pressure, inlet.enthalpy, spec.inlet_K)
    states = fill(entry, 4*paths)
    for path in 1:paths
        heat = 0.0
        for section in 1:3
            col = reverse_flow ? 4-section : section
            index = second_side && paths == 3 ? 3*(col-1)+path : 3*(path-1)+col
            heat += powers[index]*paths
            goal = inlet.enthalpy + (second_side ? heat : -heat)/spec.mass_kg_s
            offset = 4*(path-1) + (reverse_flow ? col : col+1)
            states[offset] = rated_temperature(fluid, pressure, goal, spec.inlet_K)
        end
    end
    return states
end

function rated_reference(spec, fluid, power)
    inlet = rated_state(fluid, spec.inlet_K, spec.inlet_Pa)
    pressure = rated_pressure(spec)
    first_state = rated_temperature(fluid, pressure, inlet.enthalpy, spec.inlet_K)
    last_state = rated_temperature(fluid, pressure, inlet.enthalpy - power/spec.mass_kg_s, spec.inlet_K)
    rated_limits(fluid, last_state.temp, spec.inlet_Pa-spec.drop_Pa)
    return first_state, last_state, rated_film(spec, first_state, last_state, spec.mass_kg_s)
end

# 축적 질량은 네 체적의 산술 평균이다. 압력에는 세 구간의 양 끝 밀도를 각각 평균한다.
@inline function rated_loss_density(states)
    total = 0.0
    for i in 1:4:length(states)
        total += states[i].rho + 2*states[i+1].rho + 2*states[i+2].rho + states[i+3].rho
    end
    return total / (6 * (length(states) ÷ 4))
end

function rated_channel(spec, fluid, states, length_scale)
    density = rated_loss_density(states)
    mass = spec.mass_kg_s
    loss = 2*density*spec.drop_Pa / (mass*hypot(mass,rated_threshold(spec)))
    pressure = something(spec.pressure_Pa, rated_pressure(spec))
    profile = [something(spec.temperature_K, data.temp) for data in states]
    for temp in profile
        rated_limits(fluid, temp, pressure)
    end
    if !isfinite(loss) || !isfinite(length_scale) || min(loss,length_scale) <= 0
        throw(ArgumentError("invalid exchanger size or loss coefficient"))
    end
    channel_type = fluid isa GasProperties ? RatedGas : RatedLiquid
    return channel_type(spec, fluid, loss, length_scale, pressure, first(profile), profile)
end

# 정격의 두 국소 열전달 계수로 벽 온도와 크기당 전달 열량을 구한다.
function rated_design_pair(fluid1, fluid2, left1, right1, left2, right2, ratio1, ratio2, count)
    temp1 = (left1.temp + right1.temp) / 2
    temp2 = (left2.temp + right2.temp) / 2
    temperature = (ratio1*temp1 + ratio2*temp2) / (ratio1+ratio2)
    return temperature, (temp1 - temp2) / (1/ratio1 + 1/ratio2) / count
end

# 정격에서 두 유로의 평균 열전달률을 같게 둔다. 구간별 열량과 한 개의 공통 크기를 함께 결정한다.
function size_exchanger(specs, fluids, arrangement, power, outlet, capacity, wall_temp)
    spec1, spec2 = specs
    fluid1, fluid2 = fluids
    if !isnothing(outlet)
        inlet = rated_state(fluid1, spec1.inlet_K, spec1.inlet_Pa)
        exit = rated_state(fluid1, outlet, spec1.inlet_Pa-spec1.drop_Pa)
        power = spec1.mass_kg_s * (inlet.enthalpy - exit.enthalpy)
    end
    if !isfinite(power) || iszero(power)
        throw(ArgumentError("specify a finite nonzero nominal power"))
    end
    start1, stop1, base1 = rated_reference(spec1, fluid1, power)
    start2, stop2, base2 = rated_reference(spec2, fluid2, -power)
    sign_flow = sign(power)
    if (start1.temp-stop2.temp)*sign_flow <= 0 || (stop1.temp-start2.temp)*sign_flow <= 0
        throw(ArgumentError("nominal power exceeds the available inlet temperature difference"))
    end
    if arrangement === :parallel && (stop1.temp-stop2.temp)*sign_flow <= 0
        throw(ArgumentError("parallel-flow outlet temperatures cannot cross"))
    end
    paths = rated_paths(arrangement)
    count = 3*paths
    powers = fill(power/count, count)
    wall = similar(powers)
    conductance = similar(powers)
    for iteration in 1:160
        first_states = rated_profile(spec1, fluid1, false, arrangement, powers)
        second_states = rated_profile(spec2, fluid2, true, arrangement, powers)
        for i in 1:count
            left, _ = rated_indices(i, false, paths)
            right, _ = rated_indices(i, true, paths)
            first_in, first_out = first_states[left], first_states[left+1]
            second_in, second_out = second_states[right], second_states[right+1]
            ratio1 = rated_film(spec1, first_in, first_out, spec1.mass_kg_s) / base1
            ratio2 = rated_film(spec2, second_in, second_out, spec2.mass_kg_s) / base2
            wall[i], conductance[i] = rated_design_pair(fluid1, fluid2, first_in, first_out,
                second_in, second_out, ratio1, ratio2, count)
        end
        common = power / sum(conductance)
        if !isfinite(common) || common <= 0
            throw(ArgumentError("infeasible nominal heat transfer"))
        end
        difference = maximum(i -> abs(common*conductance[i]-powers[i]), 1:count)
        if difference <= 1e-11 * abs(power)
            if any(value -> value*sign_flow <= 0, conductance)
                throw(ArgumentError("reversed heat transfer in nominal segment"))
            end
            channel1 = rated_channel(spec1, fluid1, first_states, common/base1)
            channel2 = rated_channel(spec2, fluid2, second_states, common/base2)
            if !isnothing(wall_temp)
                fill!(wall, wall_temp)
            end
            boundary = RatedWall(arrangement, power, outlet, capacity, wall_temp, wall)
            return FlowHeatExchanger(channel1, channel2, boundary)
        end
        relaxation = iteration < 12 ? 1.0 : 0.35
        for i in 1:count
            powers[i] += relaxation * (common*conductance[i] - powers[i])
        end
    end
    throw(ArgumentError("system-level exchanger sizing did not converge"))
end

function FlowHeatExchanger{A,B,RatedWall}(; arrangement=:counter, model=:standard, power_W=nothing,
        outlet_1_K=nothing, side_1=(), side_2=(), wall_mass_kg=0.0,
        wall_specific_heat_J_kgK=490.0, initial_wall_K=nothing) where {A<:RatedChannel,B<:RatedChannel}
    flow = liquid_choice(arrangement, :arrangement, (:counter, :parallel, :cross))
    if !isnothing(power_W) && !isnothing(outlet_1_K)
        throw(ArgumentError("specify either nominal power or the first outlet temperature"))
    end
    power = Float64(something(power_W, 1000.0))
    outlet = isnothing(outlet_1_K) ? nothing : positive_thermal_parameter(outlet_1_K, :outlet_1_K)
    wall_temp = isnothing(initial_wall_K) ? nothing : positive_thermal_parameter(initial_wall_K, :initial_wall_K)
    mass = nonnegative_valve_parameter(wall_mass_kg, :wall_mass_kg)
    capacity = mass * positive_thermal_parameter(wall_specific_heat_J_kgK, :wall_specific_heat_J_kgK)
    if !isfinite(capacity) || !isnothing(wall_temp) && capacity <= 0
        throw(ArgumentError("initial wall temperature requires finite positive wall capacity"))
    end
    compatible = liquid_choice(model, :model, (:standard,:simscape_r2026a)) === :simscape_r2026a
    first_spec = rated_stream(A === RatedGas, true, compatible; exchanger_options(side_1, :side_1)...)
    second_spec = rated_stream(B === RatedGas, false, compatible; exchanger_options(side_2, :side_2)...)
    return size_exchanger((first_spec,second_spec), (rated_fluid(A),rated_fluid(B)), flow,
        power, outlet, capacity, wall_temp)
end

function with_domain_parameters(c::RatedMachine, ports)
    if ports[1] === c.first.fluid && ports[5] === c.second.fluid
        return c
    end
    # 연결된 회로가 실제 물성을 정하므로 유체가 바뀌면 이전 크기를 재사용하지 않는다.
    wall = c.transfer
    return size_exchanger((c.first.spec,c.second.spec), (ports[1],ports[5]),
        wall.arrangement, wall.power_W, wall.outlet_K, wall.capacity_J_K, wall.initial_K)
end

port_domains(::RatedGas) = (GAS_TWO_PORTS..., Thermal)
port_domains(::RatedLiquid) = (TL_TWO_PORTS..., Thermal)
port_node_suffixes(::RatedGas) = (GAS_TWO_PORT_SUFFIXES..., "")
port_node_suffixes(::RatedLiquid) = (TL_TWO_PORT_SUFFIXES..., "")
component_states(c::RatedChannel) = 1 + length(c.profile_K)
component_states(wall::RatedWall) = wall.capacity_J_K > 0 ? length(wall.profile_K) : 0
# 큰 절대압 두 개의 차에서 미세한 유량을 잃지 않도록 초기 압력에 대한 증분을 적분한다.
initial_states(c::RatedChannel) = [0.0; c.profile_K]
initial_states(wall::RatedWall) = wall.capacity_J_K > 0 ? copy(wall.profile_K) : Float64[]
component_internals(::RatedChannel) = 7
initial_internals(c::RatedChannel) = [0.0, 0.0, 0.0, 0.0, first(c.profile_K), c.profile_K[4], 0.0]

function limit_newton_step!(c::RatedChannel, view, point, step)
    clip_port_temperature_steps!(step, view, 2)
    for i in (5, 6)
        clip_newton_step!(step, view.internals[i], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

@inline function rated_field(c, view, point)
    pressure = c.initial_pressure_Pa + state(point, view, 1)
    return [rated_state(c.fluid, state(point, view, i+1), pressure) for i in eachindex(c.profile_K)]
end

@inline function rated_end(states, port, property)
    offset = port == 1 ? 1 : 4
    return sum(i -> getproperty(states[i], property), offset:4:length(states)) / (length(states)÷4)
end

function rated_port!(residual, jacobian, c::RatedGas, view, point, states, i)
    port = 2*i-1
    rows = view.internals
    area = c.spec.areas_m2[i]
    columns = (port_node(view,port), port_node(view,port+1), rows[i], rows[i+2], rows[i+4])
    values = (across(point,view,port), across(point,view,port+1), internal(point,view,i),
        internal(point,view,i+2), internal(point,view,i+4))
    pressure, temperature, mass, energy, outlet = seed_duals(values)
    inner_temp = rated_end(states, i, :temp)
    density = gas_density(c.fluid, inner_temp, c.initial_pressure_Pa + state(point,view,1))
    enthalpy = gas_enthalpy(c.fluid, inner_temp) + (mass/(area*density))^2/2
    equations = gas_port_convection(c.fluid, area, pressure, temperature, mass, energy, outlet, enthalpy)
    stamp_dual_rows!(residual, jacobian, (rows[i+2],rows[i+4]), columns, equations)
    return nothing
end

function rated_port!(residual, jacobian, c::RatedLiquid, view, point, states, i)
    rows = view.internals
    columns = ConvectionColumns(rows[i], rows[i+2], rows[i+4], 0)
    area = c.spec.areas_m2[i]
    conductance = port_conductance(c.fluid, area, 3*sqrt(4*area/π))
    inner = rated_end(states, i, :energy)
    evaluate_port_convection!(residual, jacobian, c.fluid, conductance, view, point, columns, 1.0,
        internal(point,view,i), internal(point,view,i+2), internal(point,view,i+4), inner,
        rows[i+2], rows[i+4], 2*i-1, 2*i)
    return nothing
end

function rated_momentum!(residual, jacobian, c, view, point, states)
    rows = view.internals
    offset = state(point, view, 1)
    density = rated_loss_density(states)
    for i in 1:2
        mass = only(seed_duals((internal(point,view,i),)))
        drop = c.loss * mass * hypot(mass, rated_threshold(c.spec)) / (4*density)
        port = 2*i-1
        residual[rows[i]] += (across(point,view,port) - c.initial_pressure_Pa) - offset - drop.value
        add_jacobian!(jacobian, rows[i], port_node(view,port), 1.0)
        add_jacobian!(jacobian, rows[i], rows[i], -drop.partials[1])
        rated_port!(residual, jacobian, c, view, point, states, i)
    end
    residual[rows[7]] += across(point,view,5) - rated_end(states, 1, :temp)
    add_jacobian!(jacobian, rows[7], port_node(view,5), 1.0)
    for (port, index) in ((1,1), (2,3), (3,2), (4,4), (5,7))
        add_flow!(residual, view, port, internal(point,view,index))
        add_jacobian!(jacobian, port_node(view,port), rows[index], 1.0)
    end
    return nothing
end

# 두 포트의 유량을 내부 경계 세 곳으로 선형 보간한다. 양쪽에서 함께 유입될 수도 있다.
@inline rated_flow(ma, mb, col) = ((4-col)*ma - col*mb)/4

function rated_cell(c, field, index, col, ma, mb, count)
    left, right = field[index], field[index+1]
    mass = rated_flow(ma, mb, col)
    film = c.geometry_m * rated_film(c.spec, left, right, mass) / count
    return (left.temp + right.temp)/2, film
end

function rated_exchange(c, view, point, fields, flows)
    wall = c.transfer
    paths = rated_paths(wall.arrangement)
    count = 3*paths
    start = last(view.states) - count
    return map(1:count) do i
        left, col1 = rated_indices(i, false, paths)
        right, col2 = rated_indices(i, true, paths)
        temp1, film1 = rated_cell(c.first, fields[1], left, col1, flows[1], flows[2], count)
        temp2, film2 = rated_cell(c.second, fields[2], right, col2, flows[3], flows[4], count)
        if wall.capacity_J_K > 0
            temperature = point.x[start+i]
            return film1 * (temperature-temp1), film2 * (temperature-temp2)
        end
        power = (temp2 - temp1) * film1 * film2 / (film1 + film2)
        return power, -power
    end
end

function evaluate!(residual, jacobian, c::RatedMachine, view, point, mode)
    left, right = exchanger_view(c, view, 1), exchanger_view(c, view, 2)
    fields = (rated_field(c.first, left, point), rated_field(c.second, right, point))
    rated_momentum!(residual, jacobian, c.first, left, point, fields[1])
    rated_momentum!(residual, jacobian, c.second, right, point, fields[2])
    columns = (left.internals[1],left.internals[2],right.internals[1],right.internals[2])
    duals = seed_duals(ntuple(i -> point.z[columns[i]], 4))
    heat = rated_exchange(c, view, point, fields, duals)
    add_exchanger_power!(residual, jacobian, port_node(left,5), columns, -sum(first, heat))
    add_exchanger_power!(residual, jacobian, port_node(right,5), columns, -sum(last, heat))
    return nothing
end

function component_outputs!(outputs, c::RatedMachine, view, point, mode)
    for i in 1:2
        local_view = exchanger_view(c, view, i)
        outputs[view.outputs[i]] = internal(point, local_view, 7)
    end
    return nothing
end

@inline function rated_transport(c::RatedGas, left, right, mass, col)
    # 압력에 쓰는 유량과 같은 위치에서 단면적도 두 끝의 선형 보간값이다.
    inlet, outlet = c.spec.areas_m2
    area = ((4-col)*inlet + col*outlet)/4
    first_total = left.enthalpy + (mass/(left.rho*area))^2/2
    second_total = right.enthalpy + (mass/(right.rho*area))^2/2
    temperature = (left.temp + right.temp)/2
    density = (left.rho + right.rho)/2
    threshold = c.fluid.reversal_mach * density * area * gas_sound_speed(c.fluid, temperature)
    magnitude = hypot(mass, threshold)
    return ((mass+magnitude)*first_total + (mass-magnitude)*second_total)/2
end

@inline function rated_transport(c::RatedLiquid, left, right, mass, col)
    conductance = port_conductance(c.fluid, rated_area(c.spec))
    magnitude = hypot(mass, 2*conductance)
    return ((mass+magnitude)*left.enthalpy + (mass-magnitude)*right.enthalpy)/2
end

@inline function rated_boundary(c::RatedGas, view, point, states, first_data, i)
    mass = internal(point, view, i)
    area = c.spec.areas_m2[i]
    mean_temp = rated_end(states, i, :temp)
    density = gas_density(c.fluid, mean_temp, c.initial_pressure_Pa + state(point,view,1))
    average = gas_enthalpy(c.fluid, mean_temp) + (mass/(density*area))^2/2
    if !c.spec.compatible
        average = 0.0
        for index in (i == 1 ? 1 : 4):4:length(states)
            data = states[index]
            average += data.enthalpy + (mass/(data.rho*area))^2/2
        end
        average /= length(states) ÷ 4
    end
    local_total = first_data.enthalpy + (mass/(first_data.rho*area))^2/2
    return internal(point, view, i+2) + min(0.0,mass)*(local_total-average)
end

@inline function rated_boundary(c::RatedLiquid, view, point, states, first_data, i)
    mass = internal(point, view, i)
    pressure = across(point,view,2*i-1)
    density = tl_density(c.fluid, internal(point,view,i+4), pressure).value
    # 기본 모델은 실제 포트 에너지를 분배한다. 호환 모델의 유출은 내부 압력의 엔탈피를 사용한다.
    outside = c.spec.compatible ? rated_end(states, i, :energy) + pressure/density : rated_end(states, i, :enthalpy)
    return internal(point, view, i+2) + min(0.0,mass)*(first_data.enthalpy-outside)
end

@inline function rated_capacity(c::RatedGas, data, density)
    return density * (data.cp - specific_gas_constant(c.fluid.model))
end

@inline rated_capacity(c::RatedLiquid, data, density) = density*data.cp - data.work

function rated_rates!(dx, c, view, point, states, heat, side)
    count = length(states)
    paths = count ÷ 4
    volume = c.spec.volume_m3 / count
    density = sum(data -> data.rho, states) / count
    ma, mb = internal(point, view, 1), internal(point, view, 2)
    rate = (ma+mb)/count
    powers = [-rate * data.energy for data in states]
    for path in 1:paths
        entry = 4*path-3
        powers[entry] += rated_boundary(c, view, point, states, states[entry], 1) / paths
        powers[entry+3] += rated_boundary(c, view, point, states, states[entry+3], 2) / paths
    end
    for i in eachindex(heat)
        index, col = rated_indices(i, side == 2, paths)
        mass = rated_flow(ma, mb, col)
        flux = rated_transport(c, states[index], states[index+1], mass, col) / paths
        powers[index] -= flux
        powers[index+1] += flux
        law = rated_correlation(c.spec, states[index], states[index+1])
        fraction = rated_downstream(mass, law.threshold)
        powers[index] += (1-fraction)*heat[i][side]
        powers[index+1] += fraction*heat[i][side]
    end
    # 각 체적의 온도식을 질량 보존식에 대입하면 압력의 시간 미분 하나만 남는다.
    numerator = ma + mb
    denominator = 0.0
    for i in eachindex(states)
        data = states[i]
        capacity = rated_capacity(c, data, density)
        if !isfinite(capacity) || capacity <= 0
            throw(DomainError(capacity, "nonpositive heat capacity in system-level exchanger"))
        end
        numerator -= data.mass_t * powers[i] / capacity
        denominator += volume * (data.mass_p - data.mass_t*data.energy_p/capacity)
    end
    if !isfinite(denominator) || denominator <= 0
        throw(DomainError(denominator, "invalid compressible storage in system-level exchanger"))
    end
    dp = numerator / denominator
    dx[view.states[1]] = dp
    for i in eachindex(states)
        data = states[i]
        dx[view.states[i+1]] = (powers[i]/volume - data.energy_p*dp) / rated_capacity(c,data,density)
    end
    return nothing
end

function state_derivatives!(dx, c::RatedMachine, view, point, mode)
    left, right = exchanger_view(c, view, 1), exchanger_view(c, view, 2)
    fields = (rated_field(c.first, left, point), rated_field(c.second, right, point))
    flows = (internal(point,left,1),internal(point,left,2),internal(point,right,1),internal(point,right,2))
    heat = rated_exchange(c, view, point, fields, flows)
    rated_rates!(dx, c.first, left, point, fields[1], heat, 1)
    rated_rates!(dx, c.second, right, point, fields[2], heat, 2)
    if c.transfer.capacity_J_K > 0
        start = last(view.states) - length(heat)
        for i in eachindex(heat)
            dx[start+i] = -sum(heat[i]) * length(heat) / c.transfer.capacity_J_K
        end
    end
    return nothing
end

const RATED_EXCHANGER_KEYS = (arrangement=:arrangement, model=:model, power_W=:power_W, outlet_1_K=:outlet_1_K,
    side_1=:side_1, side_2=:side_2, wall_mass_kg=:wall_mass_kg, wall_specific_heat_J_kgK=:wall_specific_heat_J_kgK,
    initial_wall_K=:initial_wall_K)
register_network_component!("system_level_heat_exchanger_g_g", SystemLevelHeatExchangerGG,
    RATED_EXCHANGER_KEYS; symbol_keywords=(:arrangement,:model))
register_network_component!("system_level_heat_exchanger_tl_tl", SystemLevelHeatExchangerTLTL,
    RATED_EXCHANGER_KEYS; symbol_keywords=(:arrangement,:model))
register_network_component!("system_level_heat_exchanger_tl_g", SystemLevelHeatExchangerTLG,
    RATED_EXCHANGER_KEYS; symbol_keywords=(:arrangement,:model))
