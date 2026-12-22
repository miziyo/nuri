# 508b 열액체 판형 열교환기. 한 유로를 하나의 압축성 체적으로 본다.
struct PlateGeometry
    length_m::Float64
    flow_area_m2::Float64
    heat_area_m2::Float64
    diameter_m::Float64
    chevron_rad::Float64
end

# 입·출구 온도를 따로 적분하고 공통 압력을 쓰는 열액체 유로의 마찰·전열 모델.
abstract type SplitTemperatureLaw end
const SplitLiquidSide = ExchangerChannel{ThermalLiquidFluid,<:SplitTemperatureLaw}

struct CorrugatedPlate <: SplitTemperatureLaw
    geometry::PlateGeometry
    ports_m2::NTuple{2,Float64}
    friction::Union{Float64,Nothing}
    manifold::Float64
    heat::Symbol
    coefficients::NTuple{3,Float64}
    fouling_K_m2_W::Float64
end

const PlateLiquidSide = ExchangerChannel{ThermalLiquidFluid,CorrugatedPlate}

struct PlateWall
    arrangement::Symbol
    resistance_K_W::Float64
    half_capacity_J_K::Float64
    initial_wall_K::NTuple{2,Float64}
    compatible::Bool
end

"""
    PlateHeatExchangerTLTL(; plates=25, length_m=1, width_m=0.5, spacing_m=0.005, ...)

두 열액체가 판을 사이에 두고 열을 교환한다. 포트는 A1, B1, A2, B2 순서다.
출력은 각 유체가 받는 열유량 [W]이다. 각 유로는 압력, 입구와 출구 온도를 적분한다. 대류 열전달률 ε Cmin에 판과 유체의 전도 열전달률을 더한다.
기본 모드는 문서의 수력 직경, `:simscape_r2026a`는 R2026a의 유효 직경과 저유량 평활화를 쓴다.
"""
const PlateHeatExchangerTLTL = FlowHeatExchanger{PlateLiquidSide,PlateLiquidSide,PlateWall}

component_states(c::PlateWall) = c.half_capacity_J_K > 0 ? 2 : 0
initial_states(c::PlateWall) = c.half_capacity_J_K > 0 ? collect(c.initial_wall_K) : Float64[]

function CorrugatedPlate(_area; geometry, area_a_m2=0.01, area_b_m2=0.01,
        pressure_loss=:martin, friction_factor=1.7, manifold_loss=1.5,
        heat_transfer=:martin, martin_coefficients=(0.122,0.374,0.333),
        colburn_coefficients=(0.141,0.748,0.333), fouling_K_m2_W=0.0001)
    ports = (positive_area_parameter(area_a_m2, :area_a_m2), positive_area_parameter(area_b_m2, :area_b_m2))
    loss = liquid_choice(pressure_loss, :pressure_loss, (:constant, :martin))
    friction = loss === :constant ? positive_liquid_parameter(friction_factor, :friction_factor) : nothing
    manifold = nonnegative_valve_parameter(manifold_loss, :manifold_loss)
    heat = liquid_choice(heat_transfer, :heat_transfer, (:colburn, :martin))
    coefficients = heat === :martin ? martin_coefficients : colburn_coefficients
    if length(coefficients) != 3
        throw(ArgumentError("plate heat transfer requires three coefficients"))
    end
    factors = ntuple(i -> positive_liquid_parameter(coefficients[i], :coefficients), 3)
    fouling = nonnegative_valve_parameter(fouling_K_m2_W, :fouling_K_m2_W)
    return CorrugatedPlate(geometry, ports, friction, manifold, heat, factors, fouling)
end

function plate_side(geometry, settings, label)
    options = exchanger_options(settings, label)
    for key in (:area_m2, :volume_m3, :geometry, :threshold_kg_s, :dynamic_compressibility,
            :nominal_pressure_Pa, :nominal_temperature_K)
        if haskey(options, key)
            throw(ArgumentError("$label.$key is fixed by the plate geometry and liquid model"))
        end
    end
    return PlateLiquidSide(; area_m2=geometry.flow_area_m2,
        volume_m3=geometry.flow_area_m2 * geometry.length_m, geometry, options...)
end

function PlateHeatExchangerTLTL(; plates=25, length_m=1, width_m=0.5, spacing_m=5e-3,
        arrangement=:counter, chevron_degrees=60, enlargement=1.17, depth_pitch_ratio=nothing,
        thermal_resistance=false, thermal_mass=false, thickness_m=5e-4, conductivity_W_mK=15,
        density_kg_m3=7800, specific_heat_J_kgK=490, initial_wall_K=(),
        side_1=(), side_2=(), model=:standard)
    n = positive_liquid_parameter(plates, :plates)
    if !isinteger(n) || n > typemax(Int) - 1024
        throw(ArgumentError("plates must be a positive integer"))
    end
    path = positive_liquid_parameter(length_m, :length_m)
    width = positive_liquid_parameter(width_m, :width_m)
    gap = positive_liquid_parameter(spacing_m, :spacing_m)
    angle = positive_liquid_parameter(chevron_degrees, :chevron_degrees)
    if angle >= 90
        throw(ArgumentError("chevron angle must be between zero and 90 degrees"))
    end
    shape = liquid_choice(arrangement, :arrangement, (:counter, :parallel))
    compatible = liquid_choice(model, :model, (:standard, :simscape_r2026a)) === :simscape_r2026a
    if isnothing(depth_pitch_ratio)
        expansion = positive_liquid_parameter(enlargement, :enlargement)
    else
        ratio = π * positive_liquid_parameter(depth_pitch_ratio, :depth_pitch_ratio)
        expansion = (1 + hypot(1, ratio) + 4*hypot(1, ratio / sqrt(2))) / 6
    end
    if expansion < 1
        throw(ArgumentError("plate area enlargement must be at least one"))
    end
    projected = n * path * width
    area = projected * expansion
    section = (n + 1) * gap * width / 2
    diameter = 2 * gap / expansion * (compatible ? 1 : (n + 1) / n)
    if !all(isfinite, (area, section, diameter)) || min(area,section,diameter) <= 0
        throw(ArgumentError("unrepresentable plate geometry"))
    end
    # 면적 확대율을 직접 지정할 때 R2026a는 숨겨진 셰브런 각도 설정을 읽지 않는다.
    effective = compatible && isnothing(depth_pitch_ratio) ? 60.0 : angle
    geometry = PlateGeometry(path, section, area, diameter, deg2rad(effective))
    first = plate_side(geometry, side_1, :side_1)
    second = plate_side(geometry, side_2, :side_2)
    if !isa(thermal_resistance, Bool) || !isa(thermal_mass, Bool)
        throw(ArgumentError("thermal_resistance and thermal_mass must be booleans"))
    end
    thickness = positive_liquid_parameter(thickness_m, :thickness_m)
    conductivity = positive_liquid_parameter(conductivity_W_mK, :conductivity_W_mK)
    density = positive_liquid_parameter(density_kg_m3, :density_kg_m3)
    cp = positive_liquid_parameter(specific_heat_J_kgK, :specific_heat_J_kgK)
    resistance = thermal_resistance ? thickness / (projected * conductivity) : 0.0
    capacity = thermal_mass ? projected * thickness * density * cp / 2 : 0.0
    if !isfinite(resistance) || !isfinite(capacity) || thermal_mass && capacity <= 0
        throw(ArgumentError("unrepresentable plate resistance or capacity"))
    end
    if thermal_mass
        if length(initial_wall_K) != 2
            throw(ArgumentError("supply two initial wall temperatures when thermal_mass is enabled"))
        end
        initial = ntuple(i -> positive_thermal_parameter(initial_wall_K[i], :initial_wall_K), 2)
    else
        if !isempty(initial_wall_K)
            throw(ArgumentError("initial_wall_K requires thermal_mass"))
        end
        initial = (first.initial_temperature_K, second.initial_temperature_K)
    end
    wall = PlateWall(shape, resistance, capacity, initial, compatible)
    return PlateHeatExchangerTLTL(first, second, wall)
end

# Martin 마찰계수. 유동이 정지하면 f 자체 대신 유한한 f Re의 극한을 쓴다.
@inline function plate_transition(reynolds, start, stop)
    if reynolds <= start
        return zero(reynolds)
    elseif reynolds >= stop
        return one(reynolds)
    end
    x = (reynolds - start) / (stop - start)
    return x^2 * (3 - 2*x)
end

@inline function plate_friction(angle, reynolds, blend_reynolds=reynolds)
    c = cos(angle)
    common = 0.18 * tan(angle) + 0.36 * sin(angle)
    laminar = (c / sqrt(common + 64 / (reynolds*c)) +
        (1-c) / sqrt(3.8 * (597 / reynolds + 3.85)))^(-2)
    if blend_reynolds <= 1000
        return laminar
    end
    turbulent = (c / sqrt(common + 1 / (c * (1.8 * log(reynolds) - 1.5)^2)) +
        (1-c) / sqrt((3.8 * 39) / reynolds^0.289))^(-2)
    blend = plate_transition(blend_reynolds, 1000, 2000)
    return laminar + blend * (turbulent - laminar)
end

@inline function plate_pressure_drop(law::CorrugatedPlate, mass, density, viscosity)
    g = law.geometry
    section = g.flow_area_m2
    port = sum(law.ports_m2) / 2
    unit = viscosity * section / g.diameter_m
    re = abs(mass) / unit
    path = g.length_m / (g.diameter_m * section^2)
    manifold = law.manifold / port^2
    if !isnothing(law.friction)
        resistance = (manifold + law.friction * path) * hypot(mass, 100*unit)
    else
        c = cos(g.chevron_rad)
        limit = (c * sqrt(c / 64) + (1-c) / sqrt(3.8 * 597))^(-2)
        resistance = (limit * path + 100 * manifold) * unit + zero(mass)
        if re > 100
            full = abs(mass) * (manifold + plate_friction(g.chevron_rad, re) * path)
            resistance += (full - resistance) * plate_transition(re, 100, 200)
        end
    end
    return mass * resistance / (4*density)
end

# 입출구 압력이 같으면 작은 압력차를 잃지 않도록 유로별 기준 압력을 뺄 수 있다.
@inline split_reference_pressure(::SplitLiquidSide) = 0.0

function channel_momentum!(residual, jacobian, c::SplitLiquidSide, view, point)
    reference = split_reference_pressure(c)
    shift = state(point, view, 1)
    pressure = reference + shift
    inlet, outlet = state(point, view, 2), state(point, view, 3)
    density = plate_average(tl_density, c.fluid, pressure, inlet, outlet)
    viscosity = plate_average(tl_dynamic_viscosity, c.fluid, pressure, inlet, outlet)
    rows = view.internals
    for i in 1:2
        port = 2*i - 1
        mass = only(seed_duals((internal(point, view, i),)))
        drop = plate_pressure_drop(c.law, mass, density, viscosity)
        residual[rows[i]] += (across(point, view, port) - reference) - shift - drop.value
        add_jacobian!(jacobian, rows[i], port_node(view, port), 1.0)
        add_jacobian!(jacobian, rows[i], rows[i], -drop.partials[1])
    end
    # 입구 온도는 대류에, 출구 온도는 전도와 유출 에너지에 사용한다.
    residual[rows[7]] += across(point, view, 5) - inlet
    add_jacobian!(jacobian, rows[7], port_node(view, 5), 1.0)
    for (port, index) in ((1,1), (2,3), (3,2), (4,4), (5,7))
        add_flow!(residual, view, port, internal(point, view, index))
        add_jacobian!(jacobian, port_node(view, port), rows[index], 1.0)
    end
    return pressure, outlet
end

@inline function channel_port_conductance(c::SplitLiquidSide, i)
    # 포트 지름 세 배의 전도 길이. 유량 0에서 면적을 바꾼 29~31번과 대조했다.
    area = c.law.ports_m2[i]
    return port_conductance(c.fluid, area, 3 * sqrt(4 * area / π))
end

component_states(::SplitLiquidSide) = 3
initial_states(c::SplitLiquidSide) = [c.initial_pressure_Pa - split_reference_pressure(c),
    c.initial_temperature_K, c.initial_temperature_K]

@inline function plate_average(property, fluid, pressure, inlet, outlet)
    return (property(fluid, inlet, pressure).value + property(fluid, outlet, pressure).value) / 2
end

@inline function plate_storage(fluid, p, t, volume)
    rho = tl_density(fluid, t, p).value
    alpha = tl_expansion(fluid, t, p).value
    beta = tl_bulk_modulus(fluid, t, p).value
    cp = tl_specific_heat(fluid, t, p).value
    u = tl_internal_energy(fluid, t, p).value
    return (; rho, cp, u, h=u+p/rho, mass_p=rho*volume/beta, mass_t=-rho*volume*alpha,
        energy_p=volume*(p/beta-t*alpha), work=volume*p*alpha)
end

function state_derivatives!(dx, c::SplitLiquidSide, view, point, mode)
    p = split_reference_pressure(c) + state(point, view, 1)
    inlet, outlet = state(point, view, 2), state(point, view, 3)
    if !isfinite(inlet) || inlet < c.fluid.minimum_temperature_K || inlet > c.fluid.maximum_temperature_K
        throw(DomainError(inlet, "exchanger inlet temperature outside thermal liquid range"))
    end
    a = plate_storage(c.fluid, p, inlet, c.volume_m3)
    b = plate_storage(c.fluid, p, outlet, c.volume_m3)
    ma, mb = internal(point, view, 1), internal(point, view, 2)
    mass_flow = ma + mb
    flux = internal(point, view, 3) + internal(point, view, 4)
    heat = internal(point, view, 7)
    # 평균 질량의 시간 변화는 두 포트 유량의 합이다. 출구는 열교환량과 두 포트의 에너지 수지를 쓴다.
    mass = (a.rho + b.rho) * c.volume_m3 / 2
    inlet_capacity = mass * a.cp - a.work
    outlet_capacity = mass * b.cp - b.work
    # R2026a의 입구는 열원 없이 유입 에너지를 유로 체적의 1/5에 해당하는 시간 척도로 따른다.
    outflow = min(0.0,ma) + min(0.0,mb)
    inlet_power = 5 * (flux - mass_flow * a.u + outflow * (a.h-b.h))
    outlet_power = flux + heat - mass_flow * b.u
    # 질량식 한 개와 온도식 두 개를 압력에 대해 소거한다.
    mp = a.mass_p + b.mass_p - a.mass_t*a.energy_p/inlet_capacity - b.mass_t*b.energy_p/outlet_capacity
    if min(inlet_capacity,outlet_capacity,mp) <= 0 || !isfinite(mp)
        throw(DomainError((p,inlet,outlet), "invalid thermal storage in split-temperature exchanger"))
    end
    dp = (2*mass_flow - a.mass_t*inlet_power/inlet_capacity - b.mass_t*outlet_power/outlet_capacity) / mp
    dx[view.states[1]] = dp
    dx[view.states[2]] = (inlet_power - a.energy_p*dp) / inlet_capacity
    dx[view.states[3]] = (outlet_power - b.energy_p*dp) / outlet_capacity
    return nothing
end

@inline function plate_film(c, pressure, temperature, mass, compatible)
    law = c.law
    g = law.geometry
    mu = plate_average(tl_dynamic_viscosity, c.fluid, pressure, temperature...)
    k = plate_average(tl_conductivity, c.fluid, pressure, temperature...)
    pr = plate_average(tl_prandtl, c.fluid, pressure, temperature...)
    cp = plate_average(tl_specific_heat, c.fluid, pressure, temperature...)
    re = abs(mass) * g.diameter_m / (mu * g.flow_area_m2)
    # 상관식의 저유량 한계만 완화하며 천이 구간은 원래 Re로 선택한다.
    smooth = compatible ? hypot(re, 10.0) : re
    a, b, d = law.coefficients
    if smooth == 0
        nu = zero(smooth)
    elseif law.heat === :colburn
        nu = a * smooth^b * pr^d
    else
        friction = plate_friction(g.chevron_rad, smooth, re)
        nu = a * (friction * smooth^2 * sin(2*g.chevron_rad))^b * pr^d
    end
    coefficient = nu * k / g.diameter_m
    threshold = compatible ? k * g.flow_area_m2 / g.diameter_m : 0.0
    rate = compatible ? mass * cp * tanh(3 * mass * cp / threshold) : abs(mass) * cp
    film = coefficient * g.heat_area_m2 / (1 + coefficient * law.fouling_K_m2_W)
    conduction = (g.diameter_m / k + law.fouling_K_m2_W) / g.heat_area_m2
    return (; rate, film, threshold, conduction)
end

@inline function plate_rates(c, p1, temperatures_1, m1, p2, temperatures_2, m2)
    w = c.transfer
    a = plate_film(c.first, p1, temperatures_1, m1, w.compatible)
    b = plate_film(c.second, p2, temperatures_2, m2, w.compatible)
    conduction = 1 / (a.conduction + b.conduction + w.resistance_K_W)
    small, large = minmax(a.rate, b.rate)
    offset = (a.threshold + b.threshold) / 2
    if small + offset > 0
        ratio = (small + offset) / (large + offset)
        ua = 1 / (1 / a.film + 1 / b.film + w.resistance_K_W)
        ntu = ua / (small + offset)
        if w.arrangement === :parallel
            effectiveness = -expm1(-ntu * (1+ratio)) / (1+ratio)
        else
            r = w.compatible ? 0.999 * ratio : ratio
            term = -expm1(-ntu * (1-r))
            effectiveness = r == 1 ? ntu / (1+ntu) : term / ((1-r) + r*term)
        end
        convection = effectiveness * small
    else
        convection = zero(small)
    end
    films = map((a,b)) do side
        side.rate + offset > 0 ? -side.rate * expm1(-side.film / (side.rate + offset)) : zero(side.rate)
    end
    conductances = (1 / a.conduction, 1 / b.conduction)
    return (; conduction, convection, films, conductances)
end

"""
    plate_initial_wall(c, m1, m2)

판 양면의 전달열이 같은 초기 벽 온도 [K]를 구한다. 두 유량은 kg/s다.
열용량이 없는 모델의 초기 압력 평형으로 유량을 먼저 구해 `initial_wall_K`로 전달할 수 있다.
"""
function plate_initial_wall(c::PlateHeatExchangerTLTL, m1, m2)
    a, b = c.first, c.second
    t1, t2 = a.initial_temperature_K, b.initial_temperature_K
    rates = plate_rates(c, a.initial_pressure_Pa, (t1,t1), m1, b.initial_pressure_Pa, (t2,t2), m2)
    power = (rates.convection + rates.conduction) * (t1 - t2)
    one = t1 - power / (rates.films[1] + rates.conductances[1])
    two = t2 + power / (rates.films[2] + rates.conductances[2])
    return [one,two]
end

@inline plate_mass(point, side) = (internal(point, side, 1) - internal(point, side, 2)) / 2

function evaluate!(residual, jacobian, c::PlateHeatExchangerTLTL, view, point, mode)
    left, right = exchanger_view(c, view, 1), exchanger_view(c, view, 2)
    evaluate!(residual, jacobian, c.first, left, point, mode)
    evaluate!(residual, jacobian, c.second, right, point, mode)
    p1, t1, o1 = state(point, left, 1), state(point, left, 2), state(point, left, 3)
    p2, t2, o2 = state(point, right, 1), state(point, right, 2), state(point, right, 3)
    columns = (left.internals[1], left.internals[2], right.internals[1], right.internals[2])
    a, b, d, e = seed_duals(ntuple(i -> point.z[columns[i]], 4))
    rates = plate_rates(c, p1, (t1,o1), (a-b)/2, p2, (t2,o2), (d-e)/2)
    if c.transfer.half_capacity_J_K > 0
        at = last(view.states)
        first_heat = rates.films[1] * (t1 - point.x[at-1]) + rates.conductances[1] * (o1 - point.x[at-1])
        second_heat = rates.films[2] * (t2 - point.x[at]) + rates.conductances[2] * (o2 - point.x[at])
    else
        first_heat = rates.convection * (t1 - t2) + rates.conduction * (o1 - o2)
        second_heat = -first_heat
    end
    add_exchanger_power!(residual, jacobian, port_node(left, 5), columns, first_heat)
    add_exchanger_power!(residual, jacobian, port_node(right, 5), columns, second_heat)
    return nothing
end

function state_derivatives!(dx, c::PlateHeatExchangerTLTL, view, point, mode)
    left, right = exchanger_view(c, view, 1), exchanger_view(c, view, 2)
    state_derivatives!(dx, c.first, left, point, mode)
    state_derivatives!(dx, c.second, right, point, mode)
    capacity = c.transfer.half_capacity_J_K
    if capacity > 0
        p1, t1, o1 = state(point, left, 1), state(point, left, 2), state(point, left, 3)
        p2, t2, o2 = state(point, right, 1), state(point, right, 2), state(point, right, 3)
        rates = plate_rates(c, p1, (t1,o1), plate_mass(point, left), p2, (t2,o2), plate_mass(point, right))
        power = rates.convection * (t1 - t2) + rates.conduction * (o1 - o2)
        at = last(view.states)
        dx[at-1] = (-internal(point, left, 7) - power) / capacity
        dx[at] = (-internal(point, right, 7) + power) / capacity
    end
    return nothing
end

register_network_component!("plate_heat_exchanger_tl_tl", PlateHeatExchangerTLTL,
    (plates=:plates, length_m=:length_m, width_m=:width_m, spacing_m=:spacing_m,
        arrangement=:arrangement, chevron_degrees=:chevron_degrees, enlargement=:enlargement,
        depth_pitch_ratio=:depth_pitch_ratio, thermal_resistance=:thermal_resistance, thermal_mass=:thermal_mass,
        thickness_m=:thickness_m, conductivity_W_mK=:conductivity_W_mK, density_kg_m3=:density_kg_m3,
        specific_heat_J_kgK=:specific_heat_J_kgK, initial_wall_K=:initial_wall_K, side_1=:side_1,
        side_2=:side_2, model=:model); symbol_keywords=(:model, :arrangement))
