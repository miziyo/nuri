# 원심 펌프의 공칭 운전점과 양 끝점으로 양정·축 동력을 구하고 회전축을 연결한다.
struct CentrifugalPumpCurve
    nominal_flow_m3_s::Float64
    nominal_head_m::Float64
    nominal_power_W::Float64
    maximum_head_m::Float64
    maximum_flow_m3_s::Float64
    reference_speed_rad_s::Float64
    speed_threshold_fraction::Float64
    diameter_ratio::Float64
    orientation::Float64
end

function CentrifugalPumpCurve(; nominal_flow_m3_s=45e-3 / 60, nominal_head_m=40, nominal_power_W=850,
        maximum_head_m=60, maximum_flow_m3_s=80e-3 / 60, reference_speed_rad_s=1770 * RPM_TO_RAD_S,
        speed_threshold_fraction=0.01, diameter_ratio=1.0, mechanical_orientation=:positive)
    flow = positive_liquid_parameter(nominal_flow_m3_s, :nominal_flow_m3_s)
    head = positive_liquid_parameter(nominal_head_m, :nominal_head_m)
    power = positive_liquid_parameter(nominal_power_W, :nominal_power_W)
    limit = positive_liquid_parameter(maximum_flow_m3_s, :maximum_flow_m3_s)
    shutoff = positive_liquid_parameter(maximum_head_m, :maximum_head_m)
    speed = positive_liquid_parameter(reference_speed_rad_s, :reference_speed_rad_s)
    threshold = positive_liquid_parameter(speed_threshold_fraction, :speed_threshold_fraction)
    diameter = positive_liquid_parameter(diameter_ratio, :diameter_ratio)
    orientation = liquid_choice(mechanical_orientation, :mechanical_orientation, (:positive, :negative))
    if shutoff <= head
        throw(ArgumentError("maximum_head_m must exceed nominal_head_m"))
    end
    if limit <= flow || limit > flow * shutoff / (shutoff - head)
        throw(ArgumentError("maximum_flow_m3_s must exceed nominal flow and keep the head curve nonincreasing"))
    end
    return CentrifugalPumpCurve(flow, head, power, shutoff, limit, speed, threshold, diameter,
        orientation === :positive ? 1.0 : -1.0)
end

# x = q_ref / q_nom. 두 포물선의 값과 기울기를 공칭점에서 맞춘다.
# 양정과 효율이 동시에 0인 두 끝은 공통 인수를 약분해 축 동력의 극한값을 쓴다.
@inline function centrifugal_reference(curve, x, nominal, maximum_rise)
    high = maximum_rise / nominal
    span = curve.maximum_flow_m3_s / curve.nominal_flow_m3_s - 1
    if x <= 1
        y = x < 0 ? zero(x) : x
        head = high - (high - 1) * y^2
        power = head / (2 - y)
    else
        slope = 2 * (high - 1) * span
        distance = (x - 1) / span
        y = distance > 1 ? one(x) : distance
        factor = 1 + (1 - slope) * y
        head = (1 - distance) * factor
        power = (1 + span * y) * factor / (1 + y)
    end
    return head * nominal, power * curve.nominal_power_W
end

centrifugal_reference(curve::CentrifugalPumpCurve, x) =
    centrifugal_reference(curve, x, curve.nominal_head_m, curve.maximum_head_m)

# 펌프는 양정 [m], 팬은 정압 상승 [Pa]의 기준 곡선에 같은 상사 법칙을 적용한다.
@inline function centrifugal_affinity(curve, q, speed, factor=1.0)
    ratio = speed / curve.reference_speed_rad_s
    oriented = curve.orientation * ratio
    width = curve.speed_threshold_fraction
    magnitude = sqrt(oriented^2 + width^2)
    # 역회전에서 거의 같은 양의 두 수를 빼지 않도록 유리화한다.
    forward = oriented < 0 ? width^2 / (2 * (magnitude - oriented)) : (oriented + magnitude) / 2
    diameter = curve.diameter_ratio
    x = q / (curve.nominal_flow_m3_s * forward * diameter^3)
    head, power = centrifugal_reference(curve, x)
    rise = factor * head * (diameter * forward)^2
    torque = power / curve.reference_speed_rad_s * diameter^5 * ratio * sqrt(ratio^2 + (width / 10)^2)
    return rise, torque
end

@inline function centrifugal_performance(curve, density, flow, speed)
    return centrifugal_affinity(curve, flow / density, speed, density * 9.81)
end

"""
    CentrifugalPumpIL(; nominal_flow_m3_s=45e-3/60, nominal_head_m=40, nominal_power_W=850, ...)

등온 액체 원심 펌프. A는 입구, B는 출구, R은 회전축, C는 하우징이다.
입구 밀도와 유량·속도로 양정과 축 토크를 정한다. 역류에서는 영유량의 양정을 쓴다.
"""
struct CentrifugalPumpIL <: Component
    curve::CentrifugalPumpCurve
    fluid::IsothermalLiquidFluid
end

CentrifugalPumpIL(; kwargs...) = CentrifugalPumpIL(CentrifugalPumpCurve(; kwargs...), DEFAULT_ISOTHERMAL_LIQUID)
with_domain_parameters(c::CentrifugalPumpIL, ports) = CentrifugalPumpIL(c.curve, ports[1])
port_domains(::CentrifugalPumpIL) = (IsothermalLiquid, IsothermalLiquid, MechanicalRotational, MechanicalRotational)
component_internals(::CentrifugalPumpIL) = 1
is_linear(::CentrifugalPumpIL) = false

function initial_internals(c::CentrifugalPumpIL)
    density = liquid_density(c.fluid, c.fluid.atmospheric_pressure_Pa)
    return [density * c.curve.nominal_flow_m3_s]
end

"""
    CentrifugalPumpTL(; area_m2=0.01, nominal_flow_m3_s=45e-3/60, ...)

열액체 원심 펌프. A·B에는 질량과 에너지 포트가 있고 R·C는 회전축과 하우징이다.
입구의 풍상 밀도로 유량을 체적 유량으로 바꾸며 액체에 더한 동력은 (p_B − p_A) ṁ/ρ_A다.
"""
struct CentrifugalPumpTL <: Component
    curve::CentrifugalPumpCurve
    area_m2::Float64
    fluid::ThermalLiquidFluid
end

function CentrifugalPumpTL(; area_m2=0.01, kwargs...)
    area = positive_area_parameter(area_m2, :area_m2)
    return CentrifugalPumpTL(CentrifugalPumpCurve(; kwargs...), area, DEFAULT_THERMAL_LIQUID)
end

with_domain_parameters(c::CentrifugalPumpTL, ports) = CentrifugalPumpTL(c.curve, c.area_m2, ports[1])
port_domains(::CentrifugalPumpTL) = (TL_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::CentrifugalPumpTL) = (TL_TWO_PORT_SUFFIXES..., "", "")
component_internals(::CentrifugalPumpTL) = 6
is_linear(::CentrifugalPumpTL) = false
limit_newton_step!(c::CentrifugalPumpTL, view, p, step) = limit_two_port_steady_step!(step, c.fluid, view)

function initial_internals(c::CentrifugalPumpTL)
    z = two_port_steady_start(c.fluid)
    z[1] = tl_density(c.fluid, z[5], c.fluid.atmospheric_pressure_Pa).value * c.curve.nominal_flow_m3_s
    return z
end

@inline function centrifugal_shaft!(residual, jacobian, view, rotor, columns, torque)
    add_flow!(residual, view, rotor, torque.value)
    add_flow!(residual, view, rotor + 1, -torque.value)
    for i in eachindex(columns)
        add_jacobian!(jacobian, port_node(view, rotor), columns[i], torque.partials[i])
        add_jacobian!(jacobian, port_node(view, rotor + 1), columns[i], -torque.partials[i])
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, c::CentrifugalPumpIL, view, point, mode)
    pa, pb, m, wr, wc = seed_duals((across(point, view, 1), across(point, view, 2), internal(point, view, 1),
        across(point, view, 3), across(point, view, 4)))
    columns = (port_node(view, 1), port_node(view, 2), view.internals[1], port_node(view, 3), port_node(view, 4))
    rise, torque = centrifugal_performance(c.curve, liquid_density_dual(c.fluid, pa), m, wr - wc)
    evaluate_through_source!(residual, view, m.value)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    stamp_dual_rows!(residual, jacobian, (view.internals[1],), columns, (pb - pa - rise,))
    return centrifugal_shaft!(residual, jacobian, view, 3, columns, torque)
end

@inline function evaluate!(residual, jacobian, c::CentrifugalPumpTL, view, point, mode)
    fluid = c.fluid
    evaluate_two_port_steady!(residual, jacobian, fluid, port_conductance(fluid, c.area_m2), view, point)
    pa, pb, m, ta, wr, wc = seed_duals((across(point, view, 1), across(point, view, 3), internal(point, view, 1),
        internal(point, view, 5), across(point, view, 5), across(point, view, 6)))
    columns = (port_node(view, 1), port_node(view, 3), view.internals[1], view.internals[5],
        port_node(view, 5), port_node(view, 6))
    density = tl_valid_property_dual(tl_density, fluid, pa, ta)
    rise, torque = centrifugal_performance(c.curve, density, m, wr - wc)
    power = (pb - pa) * m / density
    add_energy_balance!(residual, jacobian, view, point, 0.0)
    stamp_dual_rows!(residual, jacobian, (view.internals[1], view.internals[2]), columns, (pb - pa - rise, power))
    return centrifugal_shaft!(residual, jacobian, view, 5, columns, torque)
end

const CENTRIFUGAL_KEYS = (capacity_ref_nominal=:nominal_flow_m3_s, head_ref_nominal=:nominal_head_m,
    power_ref_nominal=:nominal_power_W, head_ref_max=:maximum_head_m, capacity_ref_max=:maximum_flow_m3_s,
    omega_ref_analytic=:reference_speed_rad_s, omega_threshold_factor=:speed_threshold_fraction,
    diameter_ratio=:diameter_ratio, mech_orientation=:mechanical_orientation)
register_network_component!("centrifugal_pump_il", CentrifugalPumpIL, CENTRIFUGAL_KEYS;
    symbol_keywords=(:mechanical_orientation,))
register_network_component!("centrifugal_pump_tl", CentrifugalPumpTL, merge(CENTRIFUGAL_KEYS, (area=:area_m2,));
    symbol_keywords=(:mechanical_orientation,))
