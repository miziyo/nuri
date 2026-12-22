# 509d 직교류와 향류 냉각탑. 물과 공기가 직접 접촉하며 수조에서 보충과 유출을 계산한다.
# 신호로 주는 외기는 습공기 네트워크와 독립적이다. 공개 물성식에서 10 K 간격의 표를 만든다.
function cooling_tower_air()
    grid = vcat(collect(213.15:10:263.15),272.15,collect(273.15:10:623.15))
    raw = moist_air_raw_tables(grid)
    return MoistAirProperties(; temperatures_K=grid, saturation_pressure_Pa=raw.saturation_pressure_Pa,
        phase_change_enthalpy_J_kg=raw.phase_change_enthalpy_J_kg, air_enthalpy_J_kg=raw.air_enthalpy_J_kg,
        vapor_enthalpy_J_kg=raw.vapor_enthalpy_J_kg, air_viscosity_Pa_s=raw.air_viscosity_Pa_s,
        vapor_viscosity_Pa_s=raw.vapor_viscosity_Pa_s, air_conductivity_W_mK=raw.air_conductivity_W_mK,
        vapor_conductivity_W_mK=raw.vapor_conductivity_W_mK)
end

const COOLING_TOWER_AIR = cooling_tower_air()

struct TowerRating
    arrangement::Symbol
    water_flow::Symbol
    air_flow::Symbol
    water_rate::Float64
    air_rate::Float64
    water_in_K::Float64
    water_out_K::Float64
    air_pressure_Pa::Float64
    dry_bulb_K::Float64
    specific_humidity::Float64
    fan_power_W::Float64
    low_flow_length_m::Float64
end

struct TowerFill
    transfer_scale::Float64
    small_flow_kg_s::Float64
    nominal_volume_m3_s::Float64
    nominal_capacity_W::Float64
end

"""
    CoolingTowerTLMA(; arrangement=:counter, air_flow=:mass, humidity=:specific_humidity, ...)

내부 냉수 수조와 자동 보충을 포함한 직접 접촉식 냉각탑이다. 포트 A에는 온수를 공급하고 B에서 꺼낸다.
외기 입력은 공기 유량 [kg/s, m³/s] 또는 팬 동력 [W], 압력 [Pa], 건구 온도 [K], 습도 순서다.
습도는 비습도, 상대습도, 몰분율, 습도비 또는 습구 온도 [K]다. 출력은 현열과 잠열의 합 [W] 및
증발률 [kg/s]이다. 증발한 액체 자체의 엔탈피는 별도로 수조 수지에 포함한다.
정격 유량은 `:mass`이면 kg/s, `:volume`이면 m³/s이다. 초기 외기압이 다르면 `initial_pressure_Pa`를
그 값으로 설정한다. `low_flow_length_m`은 충전재의 저유량을 나타내는 등가 길이이다.
기본값 4×10⁴ m는 509d의 1번과 6번 회로에서 추정했으며 실제 탑의 높이가 아니다.
`automatic_makeup=false`이면 보충 유량 [m³/s]과 온도 [K] 입력, 수위 [m] 출력을 더한다.
"""
struct CoolingTowerTLMA <: Component
    tank::TankTL
    air::MoistAirProperties
    rating::TowerRating
    fill::TowerFill
    air_flow::Symbol
    humidity::Symbol
    drift::Float64
    automatic_makeup::Bool
    makeup_K::Float64
end

@inline tower_density(air,p,t,x) = p/(moist_air_gas_constant(air,x)*t)
@inline tower_liquid_h(fluid,p,t) = tl_internal_energy(fluid,t,p).value + p/tl_density(fluid,t,p).value

@inline function tower_saturated(air,p,t)
    x = saturation_specific_humidity(air,p,t)
    if x >= 1
        throw(DomainError((p,t),"냉각탑 포화 증기압이 공기 압력 이상이다"))
    end
    ratio = moist_air_humidity_ratio(x)
    return moist_air_dry_basis_enthalpy(air,t,ratio), ratio
end

function tower_capacities(fluid,air,p,t,x,mass,water,tin,tout,low_flow_length_m)
    rated_limits(fluid,tin,p)
    rated_limits(fluid,tout,p)
    h1 = first(tower_saturated(air,p,tin))
    h2 = first(tower_saturated(air,p,tout))
    # 물 입출구가 같은 온도면 포화선 기울기를 대칭 차분한다.
    if abs(tin-tout) > 1e-5
        slope = (h1-h2)/(tin-tout)
    else
        up = first(tower_saturated(air,p,tin+1e-4))
        down = first(tower_saturated(air,p,tin-1e-4))
        slope = (up-down)/2e-4
    end
    cpw = (tl_specific_heat(fluid,tin,p).value+tl_specific_heat(fluid,tout,p).value)/2
    dry = mass*(1-x)
    liquid = water*cpw/slope
    small,large = minmax(liquid,dry)
    ratio = moist_air_humidity_ratio(x)
    potential = h1-moist_air_dry_basis_enthalpy(air,t,ratio)
    cp,mu,k,pr = moist_air_pipe_properties(air,t,x)
    # 공기측 열전달률을 건공기 기준 비열로 나눈다. 일정한 기하 계수는 정격에서 소거된다.
    # Nu=3.66의 층류 하한을 등가 유량으로 바꿔 난류식과 연속으로 연결한다.
    # (3.66/a)^(1/b) S_ref/D_ref는 형상과 기준계수에 따른 길이다.
    transition = low_flow_length_m*mu/pr^(0.33/0.8)
    transport = (hypot(mass,transition)/mu)^0.8 * pr^0.33 * k * (1-x)/cp
    return (; small,large,liquid,dry,potential,cpw,slope,ratio,transport)
end

@inline function tower_effectiveness(arrangement,ntu,ratio,liquid_smaller)
    if arrangement === :counter
        r = 0.999*ratio
        term = -expm1(-ntu*(1-r))
        return term/(1-r+r*term)
    elseif liquid_smaller
        return -expm1(-ntu*wet_factor(ntu*ratio))
    end
    return -expm1(-ntu)*wet_factor(-ratio*expm1(-ntu))
end

function tower_units(arrangement,e,ratio,liquid_smaller)
    if !isfinite(e) || e <= 0 || e >= 1
        throw(ArgumentError("정격 온도와 유량으로 가능한 냉각탑 유용도는 0과 1 사이여야 한다"))
    end
    if arrangement === :counter
        r = 0.999*ratio
        return log1p(e*(1-r)/(1-e))/(1-r)
    elseif liquid_smaller
        value = ratio*log1p(-e)
        factor = ratio
    else
        value = log1p(-e*ratio)/ratio
        factor = 1.0
    end
    if value <= -1
        throw(ArgumentError("교차류 냉각탑의 최대 유용도를 초과한다"))
    end
    return -log1p(value)/factor
end

function tower_size(fluid,air,spec)
    p,t,x = spec.air_pressure_Pa,spec.dry_bulb_K,spec.specific_humidity
    rated_limits(air,t,p)
    if x >= 1 || x > saturation_specific_humidity(air,p,t) || spec.water_in_K <= spec.water_out_K
        throw(ArgumentError("정격 습도 또는 정격 냉각수 온도 순서가 잘못되었다"))
    end
    density = tower_density(air,p,t,x)
    m = spec.air_flow === :volume ? spec.air_rate*density : spec.air_rate
    win = spec.water_in_K
    w = spec.water_flow === :volume ? spec.water_rate*tl_density(fluid,win,p).value : spec.water_rate
    state = tower_capacities(fluid,air,p,t,x,m,w,win,spec.water_out_K,spec.low_flow_length_m)
    capacity = w*state.cpw*(win-spec.water_out_K)
    cutoff = 1e-4*state.small
    ratio = (state.small+cutoff)/(state.large+cutoff)
    e = capacity/(state.small*state.potential)
    ntu = tower_units(spec.arrangement,e,ratio,state.liquid < state.dry)
    scale = ntu*(state.small+cutoff)/state.transport
    if !isfinite(scale) || scale <= 0
        throw(ArgumentError("유한한 충전재 전달 계수를 지정할 수 없다"))
    end
    return TowerFill(scale,cutoff,m/density,capacity)
end

function CoolingTowerTLMA(; arrangement=:counter, air_flow=:mass, humidity=:specific_humidity,
        nominal_water_flow=:mass, nominal_air_flow=:mass, nominal_water_rate=42.7, nominal_air_rate=36.0,
        nominal_water_in_K=308.15, nominal_water_out_K=302.59, nominal_pressure_Pa=101325,
        nominal_dry_bulb_K=307.43, nominal_specific_humidity=0.0167, nominal_fan_power_W=7500,
        low_flow_length_m=4e4,
        basin_area_m2=8.0, area_a_m2=0.01, area_b_m2=0.01, drift=0.0, automatic_makeup=true,
        makeup_K=288.15, initial_temperature_K=nominal_water_out_K, initial_level_m=0.2,
        initial_pressure_Pa=nominal_pressure_Pa, gravity_m_s2=9.81)
    direction = liquid_choice(arrangement,:arrangement,(:counter,:cross))
    flow = liquid_choice(air_flow,:air_flow,(:mass,:volume,:fan_power))
    form = liquid_choice(humidity,:humidity,(:specific_humidity,:relative_humidity,
        :mole_fraction,:humidity_ratio,:wet_bulb_temperature))
    spec = TowerRating(direction,liquid_choice(nominal_water_flow,:nominal_water_flow,(:mass,:volume)),
        liquid_choice(nominal_air_flow,:nominal_air_flow,(:mass,:volume)),
        positive_liquid_parameter(nominal_water_rate,:nominal_water_rate),
        positive_liquid_parameter(nominal_air_rate,:nominal_air_rate),
        positive_thermal_parameter(nominal_water_in_K,:nominal_water_in_K),
        positive_thermal_parameter(nominal_water_out_K,:nominal_water_out_K),
        positive_liquid_parameter(nominal_pressure_Pa,:nominal_pressure_Pa),
        positive_thermal_parameter(nominal_dry_bulb_K,:nominal_dry_bulb_K),
        nonnegative_valve_parameter(nominal_specific_humidity,:nominal_specific_humidity),
        positive_thermal_parameter(nominal_fan_power_W,:nominal_fan_power_W),
        positive_liquid_parameter(low_flow_length_m,:low_flow_length_m))
    loss = nonnegative_valve_parameter(drift,:drift)
    if loss >= 1 || !isa(automatic_makeup,Bool)
        throw(ArgumentError("비산율은 1 미만이고 자동 보충 여부는 논리값이어야 한다"))
    end
    makeup = positive_thermal_parameter(makeup_K,:makeup_K)
    tank = TankTL(tank_area_m2=basin_area_m2, initial_level_m=initial_level_m, tank_pressure_Pa=initial_pressure_Pa,
        pressure_spec=:specified, gravity_m_s2=gravity_m_s2, initial_temperature_K=initial_temperature_K,
        inlet_heights_m=[0.0,0.0], inlet_areas_m2=[area_a_m2,area_b_m2])
    air = COOLING_TOWER_AIR
    fill = tower_size(tank.chamber.fluid,air,spec)
    return CoolingTowerTLMA(tank,air,spec,fill,flow,form,loss,automatic_makeup,makeup)
end

function with_domain_parameters(c::CoolingTowerTLMA, ports)
    tank = with_domain_parameters(c.tank,ports)
    fill = tower_size(tank.chamber.fluid,c.air,c.rating)
    return CoolingTowerTLMA(tank,c.air,c.rating,fill,c.air_flow,c.humidity,c.drift,c.automatic_makeup,c.makeup_K)
end

port_domains(::CoolingTowerTLMA) = TL_TWO_PORTS
port_node_suffixes(::CoolingTowerTLMA) = TL_TWO_PORT_SUFFIXES
component_states(::CoolingTowerTLMA) = 2
component_internals(::CoolingTowerTLMA) = 6
component_inputs(c::CoolingTowerTLMA) = c.automatic_makeup ? 4 : 6
component_outputs(c::CoolingTowerTLMA) = c.automatic_makeup ? 2 : 3
is_linear(::CoolingTowerTLMA) = false
has_state_dependent_coefficients(::CoolingTowerTLMA) = true
function initial_states(c::CoolingTowerTLMA)
    return [first(initial_states(c.tank)), c.tank.chamber.initial_temperature_K]
end
initial_internals(c::CoolingTowerTLMA) = initial_internals(c.tank)[1:6]

function limit_newton_step!(c::CoolingTowerTLMA, view, point, step)
    return limit_newton_step!(c.tank,view,point,step)
end

function tower_basin(c,view,point,pattern=false)
    chamber = c.tank.chamber
    # 희소 구조를 찾을 때는 압력 입력이 1 Pa다. 열의 위치는 압력과 무관하다.
    pressure = pattern ? chamber.initial_pressure_Pa : input(point,view,2)
    if !isfinite(pressure) || pressure < chamber.fluid.minimum_pressure_Pa || pressure > chamber.fluid.maximum_pressure_Pa
        throw(DomainError(pressure,"냉각탑의 수면 압력이 물성 범위를 벗어났다"))
    end
    temperature = pattern ? chamber.initial_temperature_K : state(point,view,2)
    rated_limits(chamber.fluid,temperature,pressure)
    density = tl_density(chamber.fluid,temperature,pressure).value
    energy = tl_internal_energy(chamber.fluid,temperature,pressure).value
    enthalpy = energy + pressure/density
    mass = pattern ? c.tank.shape.initial_volume_m3*density : state(point,view,1)
    volume,level = tank_inventory(c.tank.shape,mass,density)
    return (; pressure,enthalpy,temperature,density,energy,volume,level)
end

function evaluate!(residual, jacobian, c::CoolingTowerTLMA, view, point, mode)
    tank = tower_basin(c,view,point,jacobian isa JacobianPatternRecorder)
    shape = c.tank.shape
    fluid = c.tank.chamber.fluid
    for i in 1:2
        port = 2*i-1
        mass_col,power_col,temp_col = view.internals[3*i-2:3*i]
        # A는 충전재의 대기압, 수조 바닥의 B는 수두와 동압을 포함한다.
        if i == 1
            add_flow!(residual,view,port,point.z[mass_col])
            add_jacobian!(jacobian,port_node(view,port),mass_col,1.0)
            residual[mass_col] += across(point,view,port)-tank.pressure
            add_jacobian!(jacobian,mass_col,port_node(view,port),1.0)
        else
            tank_port!(residual,jacobian,view,point,shape,i,port,mass_col,tank.pressure,tank.density,tank.level)
            if jacobian isa JacobianPatternRecorder
                # 유출할 때만 생기는 동압 미분의 자리도 남긴다.
                add_jacobian!(jacobian,mass_col,mass_col,1.0)
            end
        end
        add_flow!(residual,view,port+1,point.z[power_col])
        add_jacobian!(jacobian,port_node(view,port+1),power_col,1.0)
        columns = ConvectionColumns(mass_col,power_col,temp_col,0)
        conductance = port_conductance(fluid,shape.areas_m2[i])
        evaluate_port_convection!(residual,jacobian,fluid,conductance,view,point,columns,1.0,
            point.z[mass_col],point.z[power_col],point.z[temp_col],tank.energy,power_col,temp_col,port,port+1)
    end
    return nothing
end

function tower_inlet(c,flow,p,t,value)
    air = c.air
    rated_limits(air,t,p)
    if !isfinite(flow) || flow < 0 || !isfinite(value) || value < 0
        throw(DomainError((flow,value),"유한한 음이 아닌 외기 유량과 습도를 지정한다"))
    end
    if c.humidity in (:specific_humidity,:mole_fraction) && value >= 1
        throw(DomainError(value,"물의 질량 분율과 몰 분율은 1보다 작아야 한다"))
    end
    if c.humidity === :wet_bulb_temperature && (value > t || value < air.minimum_temperature_K)
        throw(DomainError(value,"습구 온도가 유효 범위를 벗어났다"))
    end
    x = moist_air_specific_humidity(air,p,t,c.humidity,value)
    if !isfinite(x) || x < 0 || x >= 1
        throw(DomainError(x,"비습도는 0 이상이고 1 미만이어야 한다"))
    end
    density = tower_density(air,p,t,x)
    if c.air_flow === :fan_power
        # 같은 팬에서 축동력은 입구 밀도와 체적 유량의 세제곱에 비례한다.
        rating = c.rating
        base = tower_density(air,rating.air_pressure_Pa,rating.dry_bulb_K,rating.specific_humidity)
        mass = c.fill.nominal_volume_m3_s*cbrt(flow/rating.fan_power_W*base*density^2)
    else
        mass = c.air_flow === :volume ? flow*density : flow
    end
    return (;mass,x)
end

function tower_transfer(c,water,tin,tout,flow,p,t,value)
    air = c.air
    fluid = c.tank.chamber.fluid
    inlet = tower_inlet(c,flow,p,t,value)
    if !isfinite(water) || water < -1e-10
        throw(DomainError(water,"냉각탑 A 포트로 물을 공급해야 한다"))
    end
    if water <= 0 || inlet.mass == 0
        return (heat=0.0,evaporation=0.0,combined=0.0,film=tin,effectiveness=0.0,ntu=0.0,ratio=0.0)
    end
    state = tower_capacities(fluid,air,p,t,inlet.x,inlet.mass,water,tin,tout,c.rating.low_flow_length_m)
    cutoff = c.fill.small_flow_kg_s
    ratio = (state.small+cutoff)/(state.large+cutoff)
    ntu = state.transport*c.fill.transfer_scale/(state.small+cutoff)
    e = tower_effectiveness(c.rating.arrangement,ntu,ratio,state.liquid < state.dry)
    combined = e*state.small*state.potential
    fraction = -expm1(-ntu)
    film = tin-state.potential*(1-e/fraction)/state.slope
    rated_limits(fluid,film,p)
    _,surface = tower_saturated(air,p,film)
    evaporation = state.small*fraction*(surface-state.ratio)
    heat = combined-evaporation*tower_liquid_h(fluid,p,film)
    if !isfinite(heat) || !isfinite(evaporation) || evaporation > water*(1-c.drift)
        throw(DomainError(evaporation,"냉각탑 증발량이 공급량을 초과하거나 유한하지 않다"))
    end
    return (;heat,evaporation,combined,film,effectiveness=e,ntu,ratio)
end

function tower_terms(c,view,point,tank)
    return tower_transfer(c,internal(point,view,1),across(point,view,2),tank.temperature,
        input(point,view,1),tank.pressure,input(point,view,3),input(point,view,4))
end

function state_derivatives!(dx, c::CoolingTowerTLMA, view, point, mode)
    tank = tower_basin(c,view,point)
    rates = tower_terms(c,view,point,tank)
    ma,qa = internal(point,view,1),internal(point,view,2)
    mb,qb = internal(point,view,4),internal(point,view,5)
    fluid = c.tank.chamber.fluid
    lost = ma*c.drift + rates.evaporation
    temp = c.automatic_makeup ? c.makeup_K : input(point,view,6)
    rated_limits(fluid,temp,tank.pressure)
    if c.automatic_makeup
        makeup = lost
    else
        volume_flow = input(point,view,5)
        if !isfinite(volume_flow) || volume_flow < 0
            throw(DomainError(volume_flow,"보충수 체적 유량은 음수가 될 수 없다"))
        end
        makeup = volume_flow*tl_density(fluid,temp,tank.pressure).value
    end
    dm = ma + mb + makeup - lost
    power = qa*(1-c.drift) + qb - rates.combined + makeup*tower_liquid_h(fluid,tank.pressure,temp)
    power -= mb*c.tank.shape.gravity_m_s2*tank.level
    dx[view.states[1]] = dm
    # 내부 에너지 보간식의 기울기와 별개로 탑의 열용량은 정압 비열 표로 정한다.
    cp = tl_specific_heat(fluid,tank.temperature,tank.pressure).value
    capacity = cp*(state(point,view,1)+c.tank.dead_mass_kg)
    dx[view.states[2]] = (power-dm*tank.enthalpy)/capacity
    return nothing
end

function component_outputs!(outputs, c::CoolingTowerTLMA, view, point, mode)
    tank = tower_basin(c,view,point)
    rates = tower_terms(c,view,point,tank)
    outputs[view.outputs[1]] = rates.heat
    outputs[view.outputs[2]] = rates.evaporation
    if !c.automatic_makeup
        outputs[view.outputs[3]] = tank.level
    end
    return nothing
end

register_network_component!("cooling_tower_tl_ma",CoolingTowerTLMA,
    (arrangement=:arrangement,air_flow=:air_flow,humidity=:humidity,
        nominal_water_flow=:nominal_water_flow,nominal_air_flow=:nominal_air_flow,
        nominal_water_rate=:nominal_water_rate,nominal_air_rate=:nominal_air_rate,
        nominal_water_in_K=:nominal_water_in_K,nominal_water_out_K=:nominal_water_out_K,
        nominal_pressure_Pa=:nominal_pressure_Pa,nominal_dry_bulb_K=:nominal_dry_bulb_K,
        nominal_specific_humidity=:nominal_specific_humidity,nominal_fan_power_W=:nominal_fan_power_W,
        low_flow_length_m=:low_flow_length_m,basin_area_m2=:basin_area_m2,area_a_m2=:area_a_m2,area_b_m2=:area_b_m2,
        drift=:drift,automatic_makeup=:automatic_makeup,makeup_K=:makeup_K,
        initial_temperature_K=:initial_temperature_K,initial_level_m=:initial_level_m,
        initial_pressure_Pa=:initial_pressure_Pa,gravity_m_s2=:gravity_m_s2);
    symbol_keywords=(:arrangement,:air_flow,:humidity,:nominal_water_flow,:nominal_air_flow))
