# 509c 일반 형상 열액체·습공기 열교환기. 입·출구 두 온도와 압력은 유로마다 공통으로 적분한다.
struct WetExchangerLaw <: SplitTemperatureLaw
    ports_m2::NTuple{2,Float64}
    area_m2::Float64
    heat_area_m2::Float64
    fin_effective_m2::Float64
    diameter_m::Float64
    loss::Float64
    colburn::NTuple{3,Float64}
    fouling_K_m2_W::Float64
    compatible::Bool
end

const WetLiquidSide = ExchangerChannel{ThermalLiquidFluid,WetExchangerLaw}

struct WetAirSide
    law::WetExchangerLaw
    fluid::MoistAirProperties
    volume_m3::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    initial_fraction::Float64
    saturation_humidity::Float64
    condensation_time_s::Float64
end

struct WetExchangerWall
    arrangement::Symbol
    cross_flow::Symbol
    resistance_K_W::Float64
    half_capacity_J_K::Float64
    initial_wall_K::NTuple{2,Float64}
    compatible::Bool
end

"""
    HeatExchangerTLMA(; side_1=(), side_2=(), arrangement=:cross, cross_flow=:unmixed_mixed, ...)

일반 형상의 열액체·습공기 열교환기다. 열액체 A1, B1과 습공기 A2, B2 순으로 연결한다.
두 유체에 들어가는 열량 [W]과 배출되는 응축수 유량 [kg/s]을 출력한다.
전열면과 유로 체적에서 수력 직경을 계산하고 유동 방향과 혼합 조건에 맞춰 유용도를 구한다.
"""
const HeatExchangerTLMA = FlowHeatExchanger{WetLiquidSide,WetAirSide,WetExchangerWall}

function wet_side(liquid, compatible; area_m2=0.01, heat_area_m2=2, volume_m3=0.05,
        area_a_m2=0.01, area_b_m2=0.01, loss_coefficient=10, colburn_coefficients=(0.023,0.8,0.33),
        fin_area_m2=0.0, fin_efficiency=0.5, fouling_K_m2_W=1e-4, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, initial_specific_humidity=nothing, saturation_humidity=nothing,
        condensation_time_s=nothing)
    area = positive_area_parameter(area_m2, :area_m2)
    heat_area = positive_area_parameter(heat_area_m2, :heat_area_m2)
    volume = positive_liquid_parameter(volume_m3, :volume_m3)
    ports = (positive_area_parameter(area_a_m2, :area_a_m2),positive_area_parameter(area_b_m2, :area_b_m2))
    loss = positive_liquid_parameter(loss_coefficient, :loss_coefficient)
    if length(colburn_coefficients) != 3
        throw(ArgumentError("Colburn 상관식은 세 개의 계수가 필요하다"))
    end
    colburn = ntuple(i -> positive_liquid_parameter(colburn_coefficients[i], :colburn_coefficients), 3)
    fin = nonnegative_valve_parameter(fin_area_m2, :fin_area_m2)
    efficiency = nonnegative_valve_parameter(fin_efficiency, :fin_efficiency)
    foul = nonnegative_valve_parameter(fouling_K_m2_W, :fouling_K_m2_W)
    p = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    t = positive_thermal_parameter(initial_temperature_K, :initial_temperature_K)
    d = 4*volume/heat_area
    if efficiency > 1 || !isfinite(d) || d <= 0 || !isfinite(heat_area + fin*efficiency)
        throw(ArgumentError("유효한 수력 직경과 핀 효율이 필요하다"))
    end
    law = WetExchangerLaw(ports,area,heat_area,fin*efficiency,d,loss,colburn,foul,compatible)
    if liquid
        if !all(isnothing,(initial_specific_humidity,saturation_humidity,condensation_time_s))
            throw(ArgumentError("습도와 응축 시간은 습공기 쪽에만 지정한다"))
        end
        rated_limits(DEFAULT_THERMAL_LIQUID,t,p)
        return WetLiquidSide(area,volume,true,p,t,p,t,1e-3,law,DEFAULT_THERMAL_LIQUID)
    end
    x = nonnegative_valve_parameter(something(initial_specific_humidity,0.003),:initial_specific_humidity)
    rh = positive_liquid_parameter(something(saturation_humidity,1.0),:saturation_humidity)
    tau = positive_liquid_parameter(something(condensation_time_s,0.001),:condensation_time_s)
    result = WetAirSide(law,DEFAULT_MOIST_AIR,volume,p,t,x,rh,tau)
    return with_domain_parameters(result,(DEFAULT_MOIST_AIR,))
end

function with_domain_parameters(c::WetAirSide, ports)
    air = first(ports)
    p, t = c.initial_pressure_Pa, c.initial_temperature_K
    rated_limits(air,t,p)
    rh = c.saturation_humidity
    if rh > 1 || c.initial_fraction >= 1 || c.initial_fraction > saturation_specific_humidity(air,p,t,rh)
        throw(ArgumentError("초기 습공기 상태가 포화 한계를 넘는다"))
    end
    return WetAirSide(c.law,air,c.volume_m3,p,t,c.initial_fraction,rh,c.condensation_time_s)
end

function HeatExchangerTLMA(; side_1=(), side_2=(), arrangement=:cross, cross_flow=:unmixed_mixed,
        wall_resistance_K_W=0.0, wall_mass_kg=0.0, wall_specific_heat_J_kgK=490.0,
        initial_wall_K=(), model=:standard)
    compatible = liquid_choice(model,:model,(:standard,:simscape_r2026a)) === :simscape_r2026a
    first = wet_side(true,compatible; exchanger_options(side_1,:side_1)...)
    second = wet_side(false,compatible; exchanger_options(side_2,:side_2)...)
    flow = liquid_choice(arrangement,:arrangement,(:cross,:parallel,:counter))
    mixing = liquid_choice(cross_flow,:cross_flow,(:mixed_mixed,:mixed_unmixed,:unmixed_mixed,:unmixed_unmixed))
    resistance = nonnegative_valve_parameter(wall_resistance_K_W,:wall_resistance_K_W)
    mass = nonnegative_valve_parameter(wall_mass_kg,:wall_mass_kg)
    capacity = mass*positive_thermal_parameter(wall_specific_heat_J_kgK,:wall_specific_heat_J_kgK)/2
    if !isfinite(capacity) || length(initial_wall_K) != (mass > 0 ? 2 : 0)
        throw(ArgumentError("벽 열용량이 있을 때 두 초기 벽 온도를 지정한다"))
    end
    temperatures = mass > 0 ? ntuple(i -> positive_thermal_parameter(initial_wall_K[i],:initial_wall_K),2) :
        (first.initial_temperature_K,second.initial_temperature_K)
    wall = WetExchangerWall(flow,mixing,resistance,capacity,temperatures,compatible)
    return HeatExchangerTLMA(first,second,wall)
end

port_domains(::HeatExchangerTLMA) = (TL_TWO_PORTS...,MOIST_AIR_TWO_PORTS...)
port_node_suffixes(::HeatExchangerTLMA) = (TL_TWO_PORT_SUFFIXES...,MOIST_AIR_TWO_PORT_SUFFIXES...)
component_internals(::HeatExchangerTLMA) = 17
component_outputs(::HeatExchangerTLMA) = 3
component_internals(::WetAirSide) = 7
initial_internals(::WetAirSide) = zeros(7)
component_states(::WetAirSide) = 5
split_reference_pressure(c::WetLiquidSide) = c.initial_pressure_Pa
initial_states(c::WetAirSide) = [0.0,c.initial_temperature_K,c.initial_temperature_K,
    c.initial_fraction,c.initial_fraction]
component_states(c::WetExchangerWall) = c.half_capacity_J_K > 0 ? 2 : 0
initial_states(c::WetExchangerWall) = c.half_capacity_J_K > 0 ? collect(c.initial_wall_K) : Float64[]

@inline function exchanger_view(c::HeatExchangerTLMA, view, index)
    start = first(view.internals) + (index == 1 ? 0 : 9)
    count = index == 1 ? 8 : 7
    ports = index == 1 ? (1:4) : (5:10)
    nodes = [port_node(view,i) for i in ports]
    push!(nodes,start+count)
    first_state = first(view.states) + (index == 1 ? 0 : 3)
    states = first_state:(first_state + (index == 1 ? 2 : 4))
    return LocalView(nodes,start:(start+count-1),states,1:0,1:2,1:0)
end

function limit_newton_step!(c::WetAirSide, view, point, step)
    clip_moist_air_port_steps!(step,view,2)
    return nothing
end

@inline function plate_pressure_drop(law::WetExchangerLaw, mass, density, viscosity)
    threshold = law.compatible ? 100 * law.area_m2 * viscosity / law.diameter_m : 0.0
    return law.loss * mass * hypot(mass,threshold) / (4*density*law.area_m2^2)
end

@inline function wet_fields(c::WetAirSide, view, point)
    p = c.initial_pressure_Pa + state(point,view,1)
    return ntuple(2) do j
        humid_state((air=c.fluid,),state(point,view,j+1),p,state(point,view,j+3))
    end
end

function wet_momentum!(residual, jacobian, c::WetAirSide, view, point, fields)
    rows = view.internals
    a, b = fields
    density = (a.rho+b.rho)/2
    viscosity = (a.viscosity+b.viscosity)/2
    for i in 1:2
        port = 3*i-2
        columns = (port_node(view,port),port_node(view,port+1),port_node(view,port+2),rows[i],rows[i+2],rows[i+4])
        values = (across(point,view,port),across(point,view,port+1),across(point,view,port+2),
            internal(point,view,i),internal(point,view,i+2),internal(point,view,i+4))
        pressure, temp, x, mass, energy, vapor = seed_duals(values)
        area = c.law.ports_m2[i]
        drop = plate_pressure_drop(c.law,mass,density,viscosity)
        difference = (pressure-c.initial_pressure_Pa)-state(point,view,1)-drop
        total = b.enthalpy + (mass/(b.rho*area))^2/2
        fluxes = moist_air_port_convection(c.fluid,area,pressure,temp,x,mass,energy,vapor,total,b.x;
            length_scale_m=3*sqrt(4*area/π))
        stamp_dual_rows!(residual,jacobian,(rows[i],rows[i+2],rows[i+4]),columns,(difference,fluxes...))
    end
    residual[rows[7]] += across(point,view,7) - a.temp
    add_jacobian!(jacobian,rows[7],port_node(view,7),1.0)
    for (port, index) in ((1,1),(2,3),(3,5),(4,2),(5,4),(6,6),(7,7))
        add_flow!(residual,view,port,internal(point,view,index))
        add_jacobian!(jacobian,port_node(view,port),rows[index],1.0)
    end
    return nothing
end

# 건공기 1 kg당 엔탈피를 보존하는 포화 온도. 현재 압력의 포화선 위에서만 계산한다.
function wet_saturation(c, data)
    air = c.fluid
    p, x, t = data.pressure, data.x, data.temp
    target = moist_air_dry_basis_enthalpy(air,t,moist_air_humidity_ratio(x))
    function saturated(z)
        moisture = saturation_specific_humidity(air,p,z,c.saturation_humidity)
        return moist_air_dry_basis_enthalpy(air,z,moist_air_humidity_ratio(moisture))
    end
    lo = air.minimum_temperature_K
    # 과도 응답에서 일시적으로 과포화되면 등엔탈피 포화점이 건구 온도보다 높다.
    hi = min(air.maximum_temperature_K,saturation_temperature(air,p,c.saturation_humidity))
    z = max(lo,min(hi,t-5.0))
    for _ in 1:60
        h = saturated(only(seed_duals((z,))))
        error = h.value-target
        if abs(error) <= 1e-7
            # R2026a 등가 비열은 포화 엔탈피의 1 K 후진 차분에 해당한다.
            equivalent = c.law.compatible ? h.value-saturated(z-1) : h.partials[1]
            return z, equivalent
        end
        if error > 0
            hi = z
        else
            lo = z
        end
        next = z - error/h.partials[1]
        z = lo < next < hi ? next : (lo+hi)/2
    end
    throw(DomainError((p,t,x),"습공기 포화 엔탈피를 구할 수 없다"))
end

@inline function wet_film(law,mass,cp,mu,k,pr)
    area, diameter = law.area_m2, law.diameter_m
    a,b,d = law.colburn
    re = abs(mass)*diameter / (area*mu)
    regular = law.compatible ? hypot(re,10.0) : re
    coefficient = regular == 0 ? zero(re) : k/diameter * a*regular^b * pr^d
    threshold = law.compatible ? k*area/diameter : 0.0
    capacity = threshold > 0 ? mass*cp*tanh(3*mass*cp/threshold) : abs(mass)*cp
    conduction = (diameter/k+law.fouling_K_m2_W)/law.heat_area_m2
    return (; capacity, coefficient, threshold, conduction, law)
end

@inline function wet_conductance(side, scale)
    law = side.law
    h = side.coefficient * scale
    return h * (law.heat_area_m2 + law.fin_effective_m2)/(1+h*law.fouling_K_m2_W)
end

@inline wet_factor(x) = x == 0 ? one(x) : -expm1(-x)/x

@inline function wet_effectiveness(w, n, r, first_smaller)
    if w.arrangement === :parallel
        return -expm1(-n*(1+r))/(1+r)
    elseif w.arrangement === :counter
        ratio = w.compatible ? 0.999*r : r
        e = -expm1(-n*(1-ratio))
        return ratio == 1 ? n/(1+n) : e/((1-ratio)+ratio*e)
    end
    # 교차류의 지수항 (1-exp(-x))/x. 순수 열전도에서는 대류항이 0이다.
    offset = w.compatible ? 1e-3 : 0.0
    if w.cross_flow === :mixed_mixed
        return n/(1/wet_factor(n+offset)+1/wet_factor(n*r+offset)-1)
    elseif w.cross_flow === :unmixed_unmixed
        return -expm1(-n*wet_factor(r*n^0.78+offset))
    elseif (w.cross_flow === :mixed_unmixed) == first_smaller
        return -expm1(-n*wet_factor(r*n+offset))
    end
    f = wet_factor(n+offset)
    return n*f*wet_factor((n*r+offset)*f)
end

@inline function wet_ntu(w, a, b, scale, difference)
    cap1, cap2 = a.capacity, b.capacity*scale
    small, large = minmax(cap1,cap2)
    offset = (a.threshold+b.threshold)/2
    film1 = wet_conductance(a,1.0)
    film2 = wet_conductance(b,scale)
    heat = zero(cap1+cap2)
    if small > 0 && min(film1,film2) > 0
        ratio = (small+offset)/(large+offset)
        n = 1 / ((small+offset)*(1/film1 + 1/film2 + w.resistance_K_W))
        heat = wet_effectiveness(w,n,ratio,cap1 <= cap2)*small*difference
    end
    e1 = cap1+offset > 0 ? -expm1(-film1/(cap1+offset)) : zero(cap1)
    e2 = cap2+offset > 0 ? -expm1(-film2/(cap2+offset)) : zero(cap2)
    return (; heat, first=e1*cap1, second=e2*cap2)
end

# 벽-공기 간 습윤 열전달이 더 크게 냉각할 때만 습구 온도와 등가 비열을 쓴다.
function wet_exchange(c, pressure, temperatures, fields, flows, walls)
    first, second, w = c.first,c.second,c.transfer
    tin, tout = temperatures
    ma,mb,mc,md = flows
    inlet, outlet = fields
    flow = max(mc,zero(mc)) + max(md,zero(md))
    cp,mu,k,pr = channel_transport(first.fluid,tout,pressure,tin,tin,1.0)
    a = wet_film(first.law,(ma-mb)/2,cp,mu,k,pr)
    heat_capacity = (inlet.cp+moist_air_specific_heat(second.fluid,outlet.temp,inlet.x))/2
    viscosity = (inlet.viscosity+outlet.viscosity)/2
    gas_k = (inlet.conductivity+outlet.conductivity)/2
    gas_pr = (inlet.prandtl+outlet.prandtl)/2
    b = wet_film(second.law,flow,heat_capacity,viscosity,gas_k,gas_pr)
    conduction = (tout-outlet.temp)/(a.conduction+b.conduction+w.resistance_K_W)
    input = inlet.temp
    rates = wet_ntu(w,a,b,1.0,tin-input)
    # 열용량이 있는 벽과의 열교환에는 건구 온도와 현열 용량을 사용한다.
    sensible = rates.second
    scale = 1.0
    wet = false
    if tin < inlet.temp && 0 < inlet.x < 1 && flow > 0 && a.capacity > 0
        saturation, equivalent = wet_saturation(second,inlet)
        scale = equivalent*(1-inlet.x)/heat_capacity
        corrected = wet_ntu(w,a,b,scale,tin-saturation)
        if corrected.heat < rates.heat
            wet = true
            input = saturation
            rates = corrected
        end
    end
    total = rates.heat + conduction
    if w.half_capacity_J_K > 0
        q1 = rates.first*(walls[1]-tin) + (walls[1]-tout)/a.conduction
        q2 = sensible*(walls[2]-inlet.temp) + (walls[2]-outlet.temp)/b.conduction
    else
        q1, q2 = -total,total
    end
    water, drain = zero(q2),zero(q2)
    if wet && rates.second > 0
        # 물질 전달은 기체 경계층에서 일어나므로 벽과 오염층의 전도 저항은 여기서 제외한다.
        conductance = b.coefficient*(b.law.heat_area_m2 + b.law.fin_effective_m2)
        effectiveness = -expm1(-conductance/(b.capacity+b.threshold))
        wall = input + q2/((b.capacity*scale+b.threshold)*effectiveness)
        maximum_x = saturation_specific_humidity(second.fluid,inlet.pressure,wall,second.saturation_humidity)
        excess = moist_air_humidity_ratio(inlet.x)-moist_air_humidity_ratio(maximum_x)
        water = flow*(1-inlet.x)*max(zero(excess),excess)*effectiveness
        drain = water * condensed_water_enthalpy(second.fluid,wall)
    end
    return (; q1,q2,total,water,drain, first=rates.first,second=sensible,input=inlet.temp,
        conductance1=1/a.conduction, conductance2=1/b.conduction)
end

function wet_terms(c,view,point,left,right,fields,flows)
    at = last(view.states)
    walls = c.transfer.half_capacity_J_K > 0 ? (point.x[at-1],point.x[at]) : (0.0,0.0)
    liquid_temperatures = (state(point,left,2),state(point,left,3))
    return wet_exchange(c,c.first.initial_pressure_Pa+state(point,left,1),liquid_temperatures,fields,flows,walls)
end

function evaluate!(residual, jacobian, c::HeatExchangerTLMA, view, point, mode)
    left, right = exchanger_view(c,view,1), exchanger_view(c,view,2)
    evaluate!(residual,jacobian,c.first,left,point,mode)
    fields = wet_fields(c.second,right,point)
    wet_momentum!(residual,jacobian,c.second,right,point,fields)
    columns = (left.internals[1],left.internals[2],right.internals[1],right.internals[2])
    if jacobian isa JacobianPatternRecorder
        # 비습도에 1을 더하는 희소 탐색에서는 포화 해를 구하지 않고 열류의 유량 열을 기록한다.
        for row in (last(left.nodes),last(right.nodes)), column in columns
            add_jacobian!(jacobian,row,column,1.0)
        end
        return nothing
    end
    flows = seed_duals(ntuple(i -> point.z[columns[i]],4))
    heat = wet_terms(c,view,point,left,right,fields,flows)
    add_exchanger_power!(residual,jacobian,last(left.nodes),columns,-heat.q1)
    add_exchanger_power!(residual,jacobian,last(right.nodes),columns,-heat.q2)
    return nothing
end

@inline function wet_condensation(c, fields)
    b = last(fields)
    return moist_air_condensation_rate(c.fluid,c.volume_m3,c.saturation_humidity,c.condensation_time_s,
        b.pressure,b.temp,b.x)
end

# 공통 압력을 갖는 두 온도·습도 상태의 질량과 에너지 보존식.
function wet_rates!(dx, c, view, point, fields, heat)
    a, b = fields
    volume = c.volume_m3
    mass = (a.rho+b.rho)*volume/2
    ma, mb = internal(point,view,1), internal(point,view,2)
    power = internal(point,view,3) + internal(point,view,4)
    vapor = internal(point,view,5) + internal(point,view,6)
    condensed = wet_condensation(c,fields)
    removed = condensed + heat.water
    drain = condensed*condensed_water_enthalpy(c.fluid,b.temp) + heat.drain
    total = ma+mb
    # 입구는 유입 유량으로만 대류하며 역류 포트에서도 열전도와 수증기 확산은 남는다.
    inlet_energy = 0.0
    vapor_in = 0.0
    for (i,rate) in enumerate((ma,mb))
        port = 3*i-2
        area = c.law.ports_m2[i]
        inflow = max(rate,0.0)
        h = a.enthalpy + (inflow/(area*a.rho))^2/2
        energy_error, water_error = moist_air_port_convection(c.fluid,area,across(point,view,port),
            across(point,view,port+1),across(point,view,port+2),inflow,inflow*h,inflow*a.x,h,a.x;
            length_scale_m=3*sqrt(4*area/π))
        inlet_energy -= energy_error
        vapor_in -= water_error
    end
    outlet_energy = power + internal(point,view,7) - drain
    vapor_out = vapor - removed - b.x*(total-removed)
    dxi = 5*vapor_in/mass
    dxo = vapor_out/mass
    dti = 5*(inlet_energy-a.vapor_delta*vapor_in)/(mass*(a.cp-a.gas_constant))
    dto = (outlet_energy-b.energy*(total-removed)-b.vapor_delta*vapor_out)/(mass*(b.cp-b.gas_constant))
    dp = (2*(total-removed)/volume - a.mass_t*dti - b.mass_t*dto - a.mass_x*dxi - b.mass_x*dxo) /
        (a.mass_p+b.mass_p)
    dx[view.states[1]] = dp
    dx[view.states[2]] = dti
    dx[view.states[3]] = dto
    dx[view.states[4]] = dxi
    dx[view.states[5]] = dxo
    return nothing
end

function wet_point(c,view,point)
    left, right = exchanger_view(c,view,1), exchanger_view(c,view,2)
    fields = wet_fields(c.second,right,point)
    flows = (internal(point,left,1), internal(point,left,2), internal(point,right,1), internal(point,right,2))
    return left,right,fields,wet_terms(c,view,point,left,right,fields,flows)
end

function state_derivatives!(dx, c::HeatExchangerTLMA, view, point, mode)
    left,right,fields,heat = wet_point(c,view,point)
    state_derivatives!(dx,c.first,left,point,mode)
    wet_rates!(dx,c.second,right,point,fields,heat)
    half = c.transfer.half_capacity_J_K
    if half > 0
        at = last(view.states)
        dx[at-1] = (-internal(point,left,7)-heat.total)/half
        dx[at] = (-internal(point,right,7)+heat.total)/half
    end
    return nothing
end

function component_outputs!(outputs, c::HeatExchangerTLMA, view, point, mode)
    left,right,fields,heat = wet_point(c,view,point)
    outputs[view.outputs[1]] = internal(point,left,7)
    outputs[view.outputs[2]] = internal(point,right,7)
    outputs[view.outputs[3]] = wet_condensation(c.second,fields)+heat.water
    return nothing
end

"""
    wet_initial_wall(c, m1, m2)

지정한 두 유로의 초기 유량 [kg/s]에서 전달열이 균형을 이루는 양면 벽 온도 [K]다.
벽 열용량을 끈 모델에 적용한 뒤 두 값을 `initial_wall_K`로 넘긴다.
"""
function wet_initial_wall(c::HeatExchangerTLMA, m1, m2)
    a, b = c.first,c.second
    p, t = a.initial_pressure_Pa,a.initial_temperature_K
    air = humid_state((air=b.fluid,),b.initial_temperature_K,b.initial_pressure_Pa,b.initial_fraction)
    flow = (Float64(m1),-Float64(m1),Float64(m2),-Float64(m2))
    rates = wet_exchange(c,p,(t,t),(air,air),flow,(t,b.initial_temperature_K))
    one = t-rates.total/(rates.first+rates.conductance1)
    two = (rates.second*rates.input + rates.conductance2*air.temp + rates.total) /
        (rates.second+rates.conductance2)
    return [one,two]
end

register_network_component!("heat_exchanger_tl_ma",HeatExchangerTLMA,
    (side_1=:side_1,side_2=:side_2,arrangement=:arrangement,cross_flow=:cross_flow,model=:model,
        wall_resistance_K_W=:wall_resistance_K_W,wall_mass_kg=:wall_mass_kg,
        wall_specific_heat_J_kgK=:wall_specific_heat_J_kgK,initial_wall_K=:initial_wall_K);
    symbol_keywords=(:arrangement,:cross_flow,:model))
