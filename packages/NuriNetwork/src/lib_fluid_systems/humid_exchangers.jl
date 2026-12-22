# 509b 습공기가 있는 정격 열교환기. 유로마다 압력 하나와 체적별 온도·수증기 질량 분율을 적분한다.
struct HumidRating
    air::MoistAirProperties
    nominal_fraction::Float64
    initial_fraction::Float64
    saturation_humidity::Float64
    condensation_time_s::Float64
    minimum_temperature_K::Float64
    maximum_temperature_K::Float64
end

struct HumidChannel
    spec::RatedStream
    fluid::MoistAirProperties
    rating::HumidRating
    loss::Float64
    geometry_m::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    profile_K::Vector{Float64}
    humidity::Vector{Float64}
end

"""
    SystemLevelHeatExchangerMAMA(; side_1=(), side_2=(), arrangement=:counter, power_W=1000, ...)

두 습공기 유로의 입구 비습도와 질량 유량으로 열교환기를 정한다. 비습도는 수증기 질량/혼합 기체 질량이다.
포트는 A1, B1, A2, B2다. 출력은 각 유로로 들어간 열 [W] 두 개와 배출된 응축수 [kg/s] 두 개다.
정격 열량은 첫 유로를 냉각할 때 양수다. R2026a에서 MA1의 출구 온도 지정은 가열에 한한다. 정격은 비응축 조건에서 정하고 운전 중 벽과 체적 응결을 계산한다.
"""
const SystemLevelHeatExchangerMAMA = FlowHeatExchanger{HumidChannel,HumidChannel,RatedWall}

"""
    SystemLevelHeatExchangerTLMA(; side_1=(), side_2=(), arrangement=:counter, power_W=1000, ...)

열액체와 습공기 유로의 압력 강하와 열전달 성능으로 크기를 정한다. 포트는 열액체 A1, B1과 습공기 A2, B2다.
출력은 각 유로가 받은 열 [W]과 습공기에서 빠져나간 응축수 [kg/s]다.
습공기는 건공기 질량당 엔탈피 차와 벽의 포화 습도비를 사용한다.
"""
const SystemLevelHeatExchangerTLMA = FlowHeatExchanger{RatedLiquid,HumidChannel,RatedWall}

const HumidMachine = Union{SystemLevelHeatExchangerMAMA,SystemLevelHeatExchangerTLMA}

function humid_rating(air, spec, nominal, initial, saturation, time)
    x = liquid_parameter(nominal, :nominal_specific_humidity)
    x0 = liquid_parameter(initial, :initial_specific_humidity)
    rh = positive_liquid_parameter(saturation, :saturation_humidity)
    tau = positive_liquid_parameter(time, :condensation_time_s)
    if rh > 1 || min(x,x0) < 0 || max(x,x0) >= 1
        throw(ArgumentError("비습도는 [0,1), 포화 상대 습도는 (0,1]이어야 한다"))
    end
    rated_limits(air, spec.inlet_K, spec.inlet_Pa)
    if x > saturation_specific_humidity(air,spec.inlet_Pa,spec.inlet_K,rh)
        throw(ArgumentError("정격 입구가 포화 비습도를 넘는다"))
    end
    return HumidRating(air, x, x0, rh, tau, air.minimum_temperature_K, air.maximum_temperature_K)
end

function humid_stream(first_side, compatible; nominal_specific_humidity=first_side ? 0.001 : 0.003,
        initial_specific_humidity=nominal_specific_humidity, saturation_humidity=1.0,
        condensation_time_s=0.001, kwargs...)
    spec = rated_stream(true, first_side, compatible; kwargs...)
    rating = humid_rating(DEFAULT_MOIST_AIR, spec, nominal_specific_humidity, initial_specific_humidity,
        saturation_humidity, condensation_time_s)
    return spec, rating
end

rated_limits(rating::HumidRating, temp, pressure) = rated_limits(rating.air, temp, pressure)

@inline function humid_state(rating, temp, pressure, fraction)
    air = rating.air
    rated_limits(air, temp, pressure)
    x = moist_air_fraction(fraction)
    gas_constant = moist_air_gas_constant(air,x)
    rho = pressure / (gas_constant * temp)
    cp, viscosity, conductivity, prandtl = moist_air_pipe_properties(air,temp,x)
    enthalpy = moist_air_enthalpy(air,temp,x)
    energy = enthalpy - gas_constant * temp
    diff = air.vapor_gas_constant_J_kgK - air.dry_air_gas_constant_J_kgK
    vapor_delta = water_vapor_enthalpy(air,temp) - dry_air_enthalpy(air,temp) - diff*temp
    return (; temp, pressure, x, rho, cp, viscosity, conductivity, prandtl, enthalpy, energy, vapor_delta,
        gas_constant, mass_p=rho/pressure, mass_t=-rho/temp, mass_x=-rho*diff/gas_constant)
end

rated_state(rating::HumidRating, temp, pressure) = humid_state(rating, temp, pressure, rating.nominal_fraction)

# 압력 손실 계산에는 유로 평균 비체적의 역수를 쓴다.
function humid_loss_density(states)
    total = 0.0
    for i in 1:4:length(states)
        total += 1/states[i].rho + 2/states[i+1].rho + 2/states[i+2].rho + 1/states[i+3].rho
    end
    return (6 * (length(states) ÷ 4)) / total
end

function rated_channel(spec, rating::HumidRating, states, length_scale)
    mass = spec.mass_kg_s
    loss = 2*humid_loss_density(states)*spec.drop_Pa / (mass*hypot(mass,rated_threshold(spec)))
    pressure = something(spec.pressure_Pa, rated_pressure(spec))
    profile = [something(spec.temperature_K, data.temp) for data in states]
    fraction = fill(rating.initial_fraction, length(states))
    for temp in profile
        rated_limits(rating, temp, pressure)
        limit = saturation_specific_humidity(rating.air, pressure, temp, rating.saturation_humidity)
        if rating.initial_fraction > limit
            throw(ArgumentError("초기 습공기 비습도가 해당 온도와 압력의 포화값을 넘는다"))
        end
    end
    if !isfinite(loss) || !isfinite(length_scale) || min(loss,length_scale) <= 0
        throw(ArgumentError("invalid humid exchanger size or loss coefficient"))
    end
    return HumidChannel(spec, rating.air, rating, loss, length_scale, pressure, first(profile), profile, fraction)
end

# 습공기 유로는 h̄ = h_a + W (h_v + h_fg,0)와 c̄_p = c_p/(1−x)를 사용한다.
# 벽 응축수는 유로에서 제거하므로 물의 엔탈피 기준을 수증기와 같게 옮긴다.
@inline function humid_cell(rating::HumidRating, left, right, fraction=left.x)
    air = rating.air
    temp = (left.temp + right.temp)/2
    W = moist_air_humidity_ratio(fraction)
    cp = (moist_air_specific_heat(air,left.temp,fraction) + moist_air_specific_heat(air,right.temp,fraction)) /
        (2 * dry_air_mass_fraction(fraction))
    enthalpy = (moist_air_dry_basis_enthalpy(air,left.temp,W) +
        moist_air_dry_basis_enthalpy(air,right.temp,W))/2
    return (; temp, rating, pressure=left.pressure, W, cp, enthalpy)
end

@inline humid_cell(::ThermalLiquidFluid, left, right) = (temp=(left.temp + right.temp)/2,)

@inline function humid_transfer(cell, wall_K)
    if !hasproperty(cell,:rating)
        return (power=wall_K-cell.temp, water=zero(wall_K), drain=zero(wall_K))
    end
    air = cell.rating.air
    saturation = saturation_specific_humidity(air, cell.pressure, wall_K, cell.rating.saturation_humidity)
    ratio = min(cell.W, moist_air_humidity_ratio(saturation))
    water = (cell.W - ratio) / cell.cp
    drain = water * condensed_water_enthalpy(air,wall_K)
    delta = moist_air_dry_basis_enthalpy(air,wall_K,ratio) - cell.enthalpy
    power = delta/cell.cp + drain + water * air.phase_change_reference_enthalpy_J_kg
    return (; power, water, drain)
end

@inline function humid_values(cell)
    if hasproperty(cell, :rating)
        return merge(cell, (W=dual_value(cell.W), cp=dual_value(cell.cp), enthalpy=dual_value(cell.enthalpy)))
    end
    return cell
end

# 무용량 벽에서 Q₁ + Q₂ = 0을 푼다. 유량에 대한 미분은 수렴한 벽 온도의 음함수 미분이다.
function humid_equilibrium(a, b, film1, film2)
    f1, f2 = dual_value(film1), dual_value(film2)
    first_cell, second_cell = humid_values(a), humid_values(b)
    lower = min(a.temp,b.temp) - 5.0
    upper = max(a.temp,b.temp) + 5.0
    temp = (f1*a.temp + f2*b.temp) / (f1+f2)
    for _ in 1:40
        test = only(seed_duals((temp,)))
        first = humid_transfer(first_cell,test).power
        second = humid_transfer(second_cell,test).power
        balance = first*f1 + second*f2
        slope = balance.partials[1]
        if abs(balance.value) <= 1e-11*(f1+f2)
            total = film1*humid_transfer(a,temp).power + film2*humid_transfer(b,temp).power
            return temp - (total - dual_value(total))/slope
        end
        if balance.value > 0
            upper = temp
        else
            lower = temp
        end
        target = temp - balance.value / slope
        temp = lower < target < upper ? target : (lower + upper)/2
    end
    throw(ArgumentError("습공기 열교환기 벽 열수지가 수렴하지 않았다"))
end

function rated_design_pair(fluid1, fluid2::HumidRating, left1, right1, left2, right2, ratio1, ratio2, count)
    a = humid_cell(fluid1,left1,right1)
    b = humid_cell(fluid2,left2,right2)
    wall = humid_equilibrium(a,b,ratio1,ratio2)
    first = humid_transfer(a,wall)
    second = humid_transfer(b,wall)
    if first.water > 0 || second.water > 0
        throw(ArgumentError("정격 벽 응결이 없는 운전점을 지정해야 한다"))
    end
    return wall, second.power*ratio2/count
end

function FlowHeatExchanger{A,HumidChannel,RatedWall}(; arrangement=:counter, model=:standard, power_W=nothing,
        outlet_1_K=nothing, side_1=(), side_2=(), wall_mass_kg=0.0,
        wall_specific_heat_J_kgK=490.0, initial_wall_K=nothing) where {A<:Union{RatedLiquid,HumidChannel}}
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
    if A === RatedLiquid
        first_spec = rated_stream(false, true, compatible; exchanger_options(side_1, :side_1)...)
        first_fluid = DEFAULT_THERMAL_LIQUID
    else
        first_spec, first_fluid = humid_stream(true, compatible; exchanger_options(side_1, :side_1)...)
    end
    if compatible && A === HumidChannel && !isnothing(outlet) && first_spec.inlet_K > outlet
        throw(ArgumentError("R2026a의 MA1 냉각 정격은 출구 온도 대신 열량을 지정해야 한다"))
    end
    second_spec, second_fluid = humid_stream(false, compatible; exchanger_options(side_2, :side_2)...)
    return size_exchanger((first_spec,second_spec), (first_fluid,second_fluid), flow,
        power, outlet, capacity, wall_temp)
end

function humid_reload(c::HumidChannel, air)
    rating = c.rating
    return humid_rating(air, c.spec, rating.nominal_fraction, rating.initial_fraction,
        rating.saturation_humidity, rating.condensation_time_s)
end

humid_reload(c::RatedLiquid, liquid) = liquid

function with_domain_parameters(c::HumidMachine, ports)
    first_air = ports[1]
    second_air = ports[c.first isa RatedLiquid ? 5 : 7]
    if first_air === c.first.fluid && second_air === c.second.fluid
        return c
    end
    fluids = (humid_reload(c.first, first_air), humid_reload(c.second, second_air))
    wall = c.transfer
    return size_exchanger((c.first.spec,c.second.spec), fluids, wall.arrangement, wall.power_W,
        wall.outlet_K, wall.capacity_J_K, wall.initial_K)
end

port_domains(::SystemLevelHeatExchangerMAMA) = (MOIST_AIR_TWO_PORTS...,MOIST_AIR_TWO_PORTS...)
port_domains(::SystemLevelHeatExchangerTLMA) = (TL_TWO_PORTS...,MOIST_AIR_TWO_PORTS...)
port_node_suffixes(::SystemLevelHeatExchangerMAMA) = (MOIST_AIR_TWO_PORT_SUFFIXES...,MOIST_AIR_TWO_PORT_SUFFIXES...)
port_node_suffixes(::SystemLevelHeatExchangerTLMA) = (TL_TWO_PORT_SUFFIXES...,MOIST_AIR_TWO_PORT_SUFFIXES...)
component_outputs(::SystemLevelHeatExchangerMAMA) = 4
component_outputs(::SystemLevelHeatExchangerTLMA) = 3
component_states(c::HumidChannel) = 1 + 2 * length(c.profile_K)
initial_states(c::HumidChannel) = [0.0; c.profile_K; c.humidity]
# ṁA, ṁB, ΦA, ΦB, ṁw,A, ṁw,B, Q. 벽 열량 미지수는 유로마다 하나다.
component_internals(::HumidChannel) = 7
component_internals(::HumidMachine) = 16
initial_internals(::HumidChannel) = zeros(7)

@inline function exchanger_view(c::HumidMachine, view, index)
    channel = index == 1 ? c.first : c.second
    start = first(view.internals) + (index - 1) * 8
    ports = index == 1 ? 0 : (c.first isa RatedLiquid ? 4 : 6)
    length_ports = channel isa RatedLiquid ? 4 : 6
    nodes = [port_node(view, ports+i) for i in 1:length_ports]
    push!(nodes, start+7)
    first_state = first(view.states) + (index - 1) * component_states(c.first)
    states = first_state:(first_state + component_states(channel) - 1)
    return LocalView(nodes, start:(start+6), states, 1:0, 1:2, 1:0)
end

function limit_newton_step!(c::HumidChannel, view, point, step)
    clip_moist_air_port_steps!(step,view,2)
    return nothing
end

@inline function rated_field(c::HumidChannel, view, point)
    pressure = c.initial_pressure_Pa + state(point,view,1)
    count = length(c.profile_K)
    return [humid_state(c.rating,state(point,view,1+i),pressure,state(point,view,1+count+i)) for i in 1:count]
end

@inline function humid_end_energy(states, i, mass, area)
    total = zero(mass)
    for index in (i == 1 ? 1 : 4):4:length(states)
        data = states[index]
        total += data.enthalpy + (mass/(area*data.rho))^2/2
    end
    return total / (length(states) ÷ 4)
end

function rated_momentum!(residual, jacobian, c::HumidChannel, view, point, states)
    rows = view.internals
    offset = state(point,view,1)
    density = humid_loss_density(states)
    for i in 1:2
        port = 3*i-2
        columns = (port_node(view,port),port_node(view,port+1),port_node(view,port+2),rows[i],rows[i+2],rows[i+4])
        values = (across(point,view,port),across(point,view,port+1),across(point,view,port+2),
            internal(point,view,i),internal(point,view,i+2),internal(point,view,i+4))
        pressure, temp, x, mass, energy, vapor = seed_duals(values)
        area = c.spec.areas_m2[i]
        drop = c.loss * mass * hypot(mass, rated_threshold(c.spec)) / (4*density)
        difference = (pressure-c.initial_pressure_Pa) - offset - drop
        humidity = rated_end(states,i,:x)
        total = humid_end_energy(states,i,mass,area)
        fluxes = moist_air_port_convection(c.fluid,area,pressure,temp,x,mass,energy,vapor,total,humidity;
            length_scale_m=3*sqrt(4*area/π))
        stamp_dual_rows!(residual,jacobian,(rows[i],rows[i+2],rows[i+4]),columns,(difference,fluxes...))
    end
    residual[rows[7]] += across(point,view,7) - rated_end(states,1,:temp)
    add_jacobian!(jacobian,rows[7],port_node(view,7),1.0)
    for (port, index) in ((1,1),(2,3),(3,5),(4,2),(5,4),(6,6),(7,7))
        add_flow!(residual,view,port,internal(point,view,index))
        add_jacobian!(jacobian,port_node(view,port),rows[index],1.0)
    end
    return nothing
end

# 유동이 바뀌면 구간에 들어오는 쪽 비습도를 이용한다. 정지 부근에서 양쪽을 매끄럽게 잇는다.
@inline function humid_section(c::HumidChannel, fields, index, col, ma, mb)
    left, right = fields[index], fields[index+1]
    mass = rated_flow(ma,mb,col)
    fraction = rated_downstream(mass,rated_correlation(c.spec,left,right).threshold)
    inlet = fraction*left.x + (1-fraction)*right.x
    return humid_cell(c.rating,left,right,inlet)
end

@inline humid_section(c::RatedLiquid, fields, index, col, ma, mb) =
    humid_cell(c.fluid,fields[index],fields[index+1])

function humid_exchange(c, view, point, fields, flows)
    wall = c.transfer
    paths = rated_paths(wall.arrangement)
    count = 3*paths
    start = last(view.states)-count
    return map(1:count) do i
        first, col1 = rated_indices(i,false,paths)
        second, col2 = rated_indices(i,true,paths)
        _, film1 = rated_cell(c.first,fields[1],first,col1,flows[1],flows[2],count)
        _, film2 = rated_cell(c.second,fields[2],second,col2,flows[3],flows[4],count)
        a = humid_section(c.first,fields[1],first,col1,flows[1],flows[2])
        b = humid_section(c.second,fields[2],second,col2,flows[3],flows[4])
        temperature = wall.capacity_J_K > 0 ? point.x[start+i] : humid_equilibrium(a,b,film1,film2)
        f1, f2 = humid_transfer(a,temperature), humid_transfer(b,temperature)
        return (film1*f1.power,film2*f2.power, film1*f1.water,film2*f2.water, film1*f1.drain,film2*f2.drain)
    end
end

function evaluate!(residual, jacobian, c::HumidMachine, view, point, mode)
    left, right = exchanger_view(c,view,1), exchanger_view(c,view,2)
    fields = (rated_field(c.first,left,point),rated_field(c.second,right,point))
    rated_momentum!(residual,jacobian,c.first,left,point,fields[1])
    rated_momentum!(residual,jacobian,c.second,right,point,fields[2])
    columns = (left.internals[1],left.internals[2],right.internals[1],right.internals[2])
    if jacobian isa JacobianPatternRecorder
        # 희소 패턴 탐색은 모든 상태에 1 이상을 더하므로 비습도가 물리 범위를 벗어난다.
        # 무용량 벽은 양쪽 유량에, 열용량이 있는 벽은 각 유로의 두 유량에 의존한다.
        for (side, row) in enumerate((last(left.nodes),last(right.nodes)))
            for j in eachindex(columns)
                if c.transfer.capacity_J_K == 0 || cld(j,2) == side
                    add_jacobian!(jacobian,row,columns[j],1.0)
                end
            end
        end
        return nothing
    end
    duals = seed_duals(ntuple(i -> point.z[columns[i]],4))
    heat = humid_exchange(c,view,point,fields,duals)
    add_exchanger_power!(residual,jacobian,last(left.nodes),columns,-sum(first,heat))
    add_exchanger_power!(residual,jacobian,last(right.nodes),columns,-sum(row -> row[2],heat))
    return nothing
end

function humid_transport(c, left, right, mass, col)
    inlet, outlet = c.spec.areas_m2
    area = ((4-col)*inlet + col*outlet)/4
    first = left.enthalpy + (mass/(left.rho*area))^2/2
    second = right.enthalpy + (mass/(right.rho*area))^2/2
    air = c.fluid
    scale = area / (3*sqrt(4*area/π))
    heat = air.atmospheric_air_conductivity_W_mK / air.atmospheric_air_specific_heat_J_kgK * scale
    diffusion = air.atmospheric_air_density_kg_m3 * air.vapor_diffusivity_m2_s * scale
    magnitude = hypot(mass,2*heat)
    vapor = hypot(mass,2*diffusion)
    return ((mass+magnitude)*first + (mass-magnitude)*second)/2,
        ((mass+vapor)*left.x + (mass-vapor)*right.x)/2
end

function humid_boundary(c, view, point, states, first_data, i)
    flow = internal(point,view,i)
    area = c.spec.areas_m2[i]
    mean_humidity = rated_end(states,i,:x)
    mean_total = humid_end_energy(states,i,flow,area)
    total = first_data.enthalpy + (flow/(area*first_data.rho))^2/2
    return internal(point,view,i+2) + min(0.0,flow)*(total-mean_total),
        internal(point,view,i+4) + min(0.0,flow)*(first_data.x-mean_humidity)
end

function humid_bulk(c, data, volume)
    return moist_air_condensation_rate(c.fluid, volume, c.rating.saturation_humidity,
        c.rating.condensation_time_s, data.pressure, data.temp, data.x)
end

function rated_rates!(dx, c::HumidChannel, view, point, states, heat, side)
    count = length(states)
    paths = count ÷ 4
    volume = c.spec.volume_m3 / count
    density = sum(data -> data.rho, states) / count
    ma, mb = internal(point,view,1), internal(point,view,2)
    rate = (ma+mb)/count
    powers = zeros(count)
    vapor = zeros(count)
    water = zeros(count)
    for path in 1:paths
        for port in 1:2
            index = 4*path - (port == 1 ? 3 : 0)
            power, mass = humid_boundary(c,view,point,states,states[index],port)
            powers[index] += power / paths
            vapor[index] += mass / paths
        end
    end
    for i in eachindex(heat)
        index, col = rated_indices(i,side == 2,paths)
        mass = rated_flow(ma,mb,col)
        left, right = states[index], states[index+1]
        energy, moisture = humid_transport(c,left,right,mass,col)
        powers[index] -= energy/paths
        powers[index+1] += energy/paths
        vapor[index] -= moisture/paths
        vapor[index+1] += moisture/paths
        law = rated_correlation(c.spec,left,right)
        fraction = rated_downstream(mass,law.threshold)
        # 벽에서 빠져나가는 액체의 엔탈피를 뺀 뒤 하류에 분배한다.
        power = heat[i][side] - heat[i][side+4]
        removed = heat[i][side+2]
        powers[index] += (1-fraction)*power
        powers[index+1] += fraction*power
        water[index] += (1-fraction)*removed
        water[index+1] += fraction*removed
    end
    # 전체 질량에서 수증기와 건공기의 비내부에너지를 분리해 온도식을 만든다.
    numerator = ma+mb
    denominator = 0.0
    for i in eachindex(states)
        data = states[i]
        bulk = humid_bulk(c,data,volume)
        removed = water[i] + bulk
        net = rate - removed
        excess = vapor[i] - removed - data.x * net
        energy = powers[i] - bulk*condensed_water_enthalpy(c.fluid,data.temp)
        capacity = density * volume * (data.cp - data.gas_constant)
        dt = (energy - data.energy*net - data.vapor_delta*excess)/capacity
        dw = excess / (density*volume)
        dx[view.states[i+1]] = dt
        dx[view.states[i+1+count]] = dw
        numerator -= removed + volume * (data.mass_t*dt + data.mass_x*dw)
        denominator += volume * data.mass_p
    end
    dx[view.states[1]] = numerator / denominator
    return nothing
end

function humid_terms(c,view,point)
    left, right = exchanger_view(c,view,1), exchanger_view(c,view,2)
    fields = (rated_field(c.first,left,point),rated_field(c.second,right,point))
    flows = (internal(point,left,1),internal(point,left,2),internal(point,right,1),internal(point,right,2))
    heat = humid_exchange(c,view,point,fields,flows)
    return left, right, fields, heat
end

function state_derivatives!(dx, c::HumidMachine, view, point, mode)
    left, right, fields, heat = humid_terms(c,view,point)
    rated_rates!(dx,c.first,left,point,fields[1],heat,1)
    rated_rates!(dx,c.second,right,point,fields[2],heat,2)
    if c.transfer.capacity_J_K > 0
        start = last(view.states)-length(heat)
        for i in eachindex(heat)
            dx[start+i] = -(heat[i][1]+heat[i][2])*length(heat)/c.transfer.capacity_J_K
        end
    end
    return nothing
end

function component_outputs!(outputs, c::HumidMachine, view, point, mode)
    left, right, fields, heat = humid_terms(c,view,point)
    outputs[view.outputs[1]] = internal(point,left,7)
    outputs[view.outputs[2]] = internal(point,right,7)
    next = 3
    for (i, channel) in enumerate(exchanger_channels(c))
        if channel isa HumidChannel
            volume = channel.spec.volume_m3 / length(fields[i])
            bulk = sum(data -> humid_bulk(channel,data,volume),fields[i])
            outputs[view.outputs[next]] = bulk + sum(row -> row[i+2],heat)
            next += 1
        end
    end
    return nothing
end

register_network_component!("system_level_heat_exchanger_ma_ma", SystemLevelHeatExchangerMAMA,
    RATED_EXCHANGER_KEYS; symbol_keywords=(:arrangement,:model))
register_network_component!("system_level_heat_exchanger_tl_ma", SystemLevelHeatExchangerTLMA,
    RATED_EXCHANGER_KEYS; symbol_keywords=(:arrangement,:model))
