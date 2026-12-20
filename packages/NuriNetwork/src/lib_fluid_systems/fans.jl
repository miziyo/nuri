# 팬. 회전축 R·하우징 C의 상대 속도와 입구 체적 유량을 정압 상승과 토크에 연결한다.
struct FanCurve
    nominal_flow_m3_s::Float64
    nominal_pressure_Pa::Float64
    nominal_power_W::Float64
    maximum_pressure_Pa::Float64
    maximum_flow_m3_s::Float64
    reference_speed_rad_s::Float64
    speed_threshold_fraction::Float64
    diameter_ratio::Float64
    orientation::Float64
end

function FanCurve(; nominal_flow_m3_s=0.12, nominal_pressure_Pa=5400, nominal_efficiency=0.4,
        nominal_power_W=1620, mechanical_power_spec=:efficiency, maximum_pressure_Pa=6400,
        maximum_flow_m3_s=0.24, reference_speed_rad_s=3000 * RPM_TO_RAD_S,
        speed_threshold_fraction=0.01, diameter_ratio=1.0, mechanical_orientation=:positive)
    flow = positive_liquid_parameter(nominal_flow_m3_s, :nominal_flow_m3_s)
    pressure = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    specification = liquid_choice(mechanical_power_spec, :mechanical_power_spec, (:efficiency, :power))
    if specification === :efficiency
        efficiency = positive_liquid_parameter(nominal_efficiency, :nominal_efficiency)
        if efficiency > 1
            throw(ArgumentError("nominal_efficiency must not exceed one"))
        end
        power = positive_liquid_parameter(pressure * flow / efficiency, :nominal_power_W)
    else
        power = positive_liquid_parameter(nominal_power_W, :nominal_power_W)
        if power < flow * pressure
            throw(ArgumentError("nominal_power_W must cover the nominal fluid power"))
        end
    end
    limit = positive_liquid_parameter(maximum_flow_m3_s, :maximum_flow_m3_s)
    shutoff = positive_liquid_parameter(maximum_pressure_Pa, :maximum_pressure_Pa)
    speed = positive_liquid_parameter(reference_speed_rad_s, :reference_speed_rad_s)
    threshold = positive_liquid_parameter(speed_threshold_fraction, :speed_threshold_fraction)
    diameter = positive_liquid_parameter(diameter_ratio, :diameter_ratio)
    orientation = liquid_choice(mechanical_orientation, :mechanical_orientation, (:positive, :negative))
    if shutoff <= pressure
        throw(ArgumentError("maximum_pressure_Pa must exceed nominal_pressure_Pa"))
    end
    if limit <= flow || limit > flow * shutoff / (shutoff - pressure)
        throw(ArgumentError("maximum_flow_m3_s must exceed nominal flow and keep the pressure curve nonincreasing"))
    end
    return FanCurve(flow, pressure, power, shutoff, limit, speed, threshold, diameter,
        orientation === :positive ? 1.0 : -1.0)
end

centrifugal_reference(curve::FanCurve, x) =
    centrifugal_reference(curve, x, curve.nominal_pressure_Pa, curve.maximum_pressure_Pa)

"""
    FanG(; area_A_m2=0.01, area_B_m2=0.01, nominal_flow_m3_s=0.12, nominal_pressure_Pa=5400, ...)

기체 팬. 유체 A·B와 회전축 R·C를 연결한다. 정압 곡선과 상사 법칙으로 압력 상승과
축 토크를 구한다. 유체에 더하는 동력은 입구 체적 유량과 정압차의 곱이다.
"""
struct FanG <: Component
    curve::FanCurve
    area_a_m2::Float64
    area_b_m2::Float64
    gas::GasProperties
end

function FanG(; area_A_m2=0.01, area_B_m2=0.01, kwargs...)
    area_a = positive_area_parameter(area_A_m2, :area_A_m2)
    area_b = positive_area_parameter(area_B_m2, :area_B_m2)
    return FanG(FanCurve(; kwargs...), area_a, area_b, DEFAULT_GAS)
end

with_domain_parameters(c::FanG, ports) = FanG(c.curve, c.area_a_m2, c.area_b_m2, ports[1])
port_domains(::FanG) = (GAS_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::FanG) = (GAS_TWO_PORT_SUFFIXES..., "", "")
component_internals(::FanG) = 7
is_linear(::FanG) = false
initial_internals(c::FanG) = push!(gas_two_port_start(c.gas), c.gas.atmospheric_temperature_K)

function limit_newton_step!(c::FanG, view, point, step)
    limit_gas_two_port_step!(step, c.gas, view)
    clip_newton_step!(step, view.internals[7], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

# 영유량에서도 나눗셈이 없도록 입구 온도를 별도 미지수로 둔다.
# ht_I = h(T_in,A) + (q_A/S_A)²/2 + Δp v_in,A 이고 q_A = ṁ v_in,A이다.
function evaluate!(residual, jacobian, c::FanG, view, point, mode)
    add_gas_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(6), Val(7))
    values = seed_duals(gas_local_values(point, view, Val(6), Val(7)))
    pa, ta, pb, tb, rotor, casing, flow, phi_a, phi_b, total, out_a, out_b, inlet = values
    volume = 1 / gas_density(c.gas, inlet, pa)
    q = flow * volume
    rise, torque = centrifugal_affinity(c.curve, q, rotor - casing)
    pressure = pb - pa
    balance = phi_a + phi_b + pressure * q
    enthalpy = gas_enthalpy(c.gas, inlet) + (q / c.area_a_m2)^2 / 2
    incoming = (enthalpy + pressure * volume - total) / gas_specific_heat(c.gas)
    convection = gas_two_port_convection(c.gas, c.area_a_m2, c.area_b_m2,
        (pa, ta, pb, tb, flow, phi_a, phi_b, total, out_a, out_b))
    equations = (pressure - rise, balance, convection..., incoming)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return centrifugal_shaft!(residual, jacobian, view, 5, columns, torque)
end

"""
    FanMA(; area_A_m2=0.01, area_B_m2=0.01, nominal_flow_m3_s=0.12, nominal_pressure_Pa=5400, ...)

습공기 팬. A·B의 공기 질량과 수증기 질량을 보존하고 정압차에 따른 일을 전엔탈피에
더한다. 축 R·C 사이에 토크를 전달한다. 공칭 효율 또는 공칭 축 동력을 지정할 수 있다.
"""
struct FanMA <: Component
    curve::FanCurve
    area_a_m2::Float64
    area_b_m2::Float64
    air::MoistAirProperties
end

function FanMA(; area_A_m2=0.01, area_B_m2=0.01, kwargs...)
    area_a = positive_area_parameter(area_A_m2, :area_A_m2)
    area_b = positive_area_parameter(area_B_m2, :area_B_m2)
    return FanMA(FanCurve(; kwargs...), area_a, area_b, DEFAULT_MOIST_AIR)
end

with_domain_parameters(c::FanMA, ports) = FanMA(c.curve, c.area_a_m2, c.area_b_m2, ports[1])
port_domains(::FanMA) = (MOIST_AIR_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::FanMA) = (MOIST_AIR_TWO_PORT_SUFFIXES..., "", "")
component_internals(::FanMA) = 7
is_linear(::FanMA) = false
initial_internals(c::FanMA) = moist_air_source_start(c.air, 7)
limit_newton_step!(c::FanMA, view, point, step) = limit_moist_air_source_step!(step, c.air, view, 7)

function evaluate!(residual, jacobian, c::FanMA, view, point, mode)
    add_moist_air_source_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(8), Val(7))
    values = seed_duals(gas_local_values(point, view, Val(8), Val(7)))
    pa, ta, xa, pb, tb, xb, rotor, casing, flow, phi_a, phi_b, vapor, total, humidity, inlet = values
    volume = moist_air_gas_constant(c.air, humidity) * inlet / pa
    q = flow * volume
    rise, torque = centrifugal_affinity(c.curve, q, rotor - casing)
    pressure = pb - pa
    balance = phi_a + phi_b + pressure * q
    enthalpy = moist_air_inner_total_enthalpy(c.air, pa, inlet, humidity, flow, c.area_a_m2)
    incoming = (enthalpy + pressure * volume - total) / moist_air_enthalpy_scale(c.air)
    a = moist_air_port_convection(c.air, c.area_a_m2, pa, ta, xa, flow, phi_a, vapor, total, humidity)
    b = moist_air_port_convection(c.air, c.area_b_m2, pb, tb, xb, -flow, phi_b, -vapor, total, humidity)
    equations = (pressure - rise, balance, a..., b..., incoming)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return centrifugal_shaft!(residual, jacobian, view, 7, columns, torque)
end

const FAN_KEYS = (flow_rate_nominal=:nominal_flow_m3_s, pressure_nominal=:nominal_pressure_Pa,
    eta_nominal=:nominal_efficiency, power_nominal=:nominal_power_W, mechanical_power_spec=:mechanical_power_spec,
    pressure_max=:maximum_pressure_Pa, flow_rate_max=:maximum_flow_m3_s,
    omega_ref_nominal=:reference_speed_rad_s, omega_threshold_factor=:speed_threshold_fraction,
    diameter_ratio=:diameter_ratio, mech_orientation=:mechanical_orientation, area_A=:area_A_m2, area_B=:area_B_m2)
register_network_component!("fan_g", FanG, FAN_KEYS; symbol_keywords=(:mechanical_orientation, :mechanical_power_spec))
register_network_component!("fan_ma", FanMA, FAN_KEYS; symbol_keywords=(:mechanical_orientation, :mechanical_power_spec))
