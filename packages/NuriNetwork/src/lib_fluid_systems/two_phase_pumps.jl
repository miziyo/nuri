# 2상 유체 회로의 펌프. 냉매가 액체로 들어오는 조건에서 두 방향의 입출구 상태를 함께 구한다.
abstract type TwoPhaseLiquidPump <: Component end

port_domains(::TwoPhaseLiquidPump) = (TWO_PHASE_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::TwoPhaseLiquidPump) = (TWO_PHASE_TWO_PORT_SUFFIXES..., "", "")
component_internals(::TwoPhaseLiquidPump) = 8
is_linear(::TwoPhaseLiquidPump) = false
limit_newton_step!(::TwoPhaseLiquidPump, view, point, step) = limit_two_phase_source_step!(step, view, 8)
initial_internals(c::TwoPhaseLiquidPump) = two_phase_source_start(c.fluid, 8)

"""
    CentrifugalPump2P(; area_m2=0.01, nominal_flow_m3_s=45e-3/60, ...)

2상 유체 원심 펌프. A·B의 질량과 에너지, 축 R과 하우징 C를 연결한다.
유입 비체적 v와 공칭 양정 곡선으로 Δp = g H/v, 유체에 더한 동력은 Δp ṁ v이다.
과냉 액체 조건에서 쓴다. 기상 압축이나 공동 현상을 포함하지 않는다.
"""
struct CentrifugalPump2P <: TwoPhaseLiquidPump
    curve::CentrifugalPumpCurve
    area_m2::Float64
    fluid::TwoPhaseFluid
end

function CentrifugalPump2P(; area_m2=0.01, kwargs...)
    area = positive_area_parameter(area_m2, :area_m2)
    return CentrifugalPump2P(CentrifugalPumpCurve(; kwargs...), area, DEFAULT_TWO_PHASE_FLUID)
end

with_domain_parameters(c::CentrifugalPump2P, ports) = CentrifugalPump2P(c.curve, c.area_m2, ports[1])

function initial_internals(c::CentrifugalPump2P)
    values = two_phase_source_start(c.fluid, 8)
    volume = two_phase_node_volume(c.fluid, c.fluid.atmospheric_pressure_Pa, values[4])
    values[1] = c.curve.nominal_flow_m3_s / volume
    return values
end

# 두 포트가 외부에 내보낼 전엔탈피는 공통이다. 각 포트의 정엔탈피에서
# 압력 일 ∫ v dp를 사다리꼴로 근사해 반대편에서 유입될 수 있는 상태를 구한다.
@inline function pump_2p_states(fluid, area, variables)
    pa, ua, pb, ub, rotor, casing, flow, power_a, power_b, total, out_a, out_b, in_a, in_b = variables
    rise = pb - pa
    va_out = two_phase_state_volume(fluid, out_a, pa)
    vb_out = two_phase_state_volume(fluid, out_b, pb)
    va_in = two_phase_state_volume(fluid, in_a, pa)
    vb_in = two_phase_state_volume(fluid, in_b, pb)
    compression_ab = (va_in + vb_out) / 2
    compression_ba = (vb_in + va_out) / 2
    ha_out = out_a + pa * va_out
    hb_out = out_b + pb * vb_out
    ha_in = in_a + pa * va_in
    hb_in = in_b + pb * vb_in
    flux = flow / area
    outgoing_a = ha_out + va_out * abs(va_out) * flux^2 / 2 - total
    outgoing_b = hb_out + vb_out * abs(vb_out) * flux^2 / 2 - total
    incoming_a = hb_out - ha_in - rise * compression_ab
    incoming_b = ha_out - hb_in - rise * compression_ba
    convection_a = two_phase_port_convection(fluid, area, pa, ua, flow, power_a, total)
    convection_b = two_phase_port_convection(fluid, area, pb, ub, -flow, power_b, total)
    equations = (convection_a, convection_b, outgoing_a, outgoing_b, incoming_a, incoming_b)
    # 방향별 물성을 연속적으로 섞는다. 전환 폭에는 평균 압력의 건도 0.5 비체적을 쓴다.
    width = two_phase_reversal_flow(fluid, area, (pa + pb) / 2)
    forward = (1 + flow / sqrt(flow^2 + width^2)) / 2
    state = (; rise, flow, speed=rotor - casing, forward, va_in, vb_in, compression_ab, compression_ba)
    return equations, state
end

@inline function pump_2p_characteristic(c::CentrifugalPump2P, view, point, variables, state)
    volume = state.forward * state.va_in + (1 - state.forward) * state.vb_in
    rise, torque = centrifugal_performance(c.curve, 1 / volume, state.flow, state.speed)
    return state.rise - rise, state.rise * state.flow * volume, torque
end

function evaluate!(residual, jacobian, c::TwoPhaseLiquidPump, view, point, mode)
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    variables = seed_duals(gas_local_values(point, view, Val(6), Val(8)))
    columns = gas_local_columns(view, Val(6), Val(8))
    states, properties = pump_2p_states(c.fluid, c.area_m2, variables)
    characteristic, power, torque = pump_2p_characteristic(c, view, point, variables, properties)
    balance = variables[8] + variables[9] + power
    stamp_dual_rows!(residual, jacobian, view.internals, columns, (characteristic, balance, states...))
    centrifugal_shaft!(residual, jacobian, view, 5, columns, torque)
    return nothing
end

register_network_component!("centrifugal_pump_2p", CentrifugalPump2P, merge(CENTRIFUGAL_KEYS, (area=:area_m2,));
    symbol_keywords=(:mechanical_orientation,))
