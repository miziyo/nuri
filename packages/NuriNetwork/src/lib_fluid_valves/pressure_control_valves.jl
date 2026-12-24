# 압력으로 열리고 닫히는 밸브: Pressure Relief, Check, Pressure-Reducing, Pressure Compensator (IL, H, G, TL, MA, 2P).
# 모든 블록이 같은 틀을 쓴다. 제어 압력 p_c (포트 압력의 1차 결합)이 설정 압력 p_set에서 p_set + Δp_range까지
# 바뀌는 동안 면적이 S_leak와 S_max 사이를 움직인다. 유량 식은 분야마다 다르다 (`flow_control_valves.jl`의 유량 설정).

"""
    PressureOpeningArea(normally_open, table_area, maximum_area_m2, leakage_area_m2, range_Pa, smoothing_factor,
        pressure_table_Pa, area_table_m2)

제어 압력에서 면적을 정하는 규칙이다.

- 선형: p̂ = (p_c − p_set)/Δp_range, p̂_s = `smoothed_opening_fraction`(p̂, f) (조각 2차식).
  상시 닫힘 (릴리프, 체크): S = S_leak + p̂_s (S_max − S_leak). 상시 열림 (감압): S = S_max − p̂_s (S_max − S_leak).
- 표: S = max(T(p_c − p_set + p₁), S_leak), p₁은 표의 첫 압력이다 (선형 보간, 끝값 밖은 끝값).
- 로지스틱 (`logistic`): p̂_s 자리에 λ = 1/(1 + exp(−4(p̂ − 1/2)))를 쓴다 (유압 3방향 감압, PC Simscape 비교, 작업 175).
"""
struct PressureOpeningArea
    normally_open::Bool
    table_area::Bool
    maximum_area_m2::Float64
    leakage_area_m2::Float64
    range_Pa::Float64
    smoothing_factor::Float64
    pressure_table_Pa::Vector{Float64}
    area_table_m2::Vector{Float64}
    logistic::Bool
end

PressureOpeningArea(normally_open, table_area, maximum_area_m2, leakage_area_m2, range_Pa, smoothing_factor,
    pressure_table_Pa, area_table_m2) = PressureOpeningArea(normally_open, table_area, maximum_area_m2,
    leakage_area_m2, range_Pa, smoothing_factor, pressure_table_Pa, area_table_m2, false)

"""
    smoothed_opening_slope(fraction, smoothing_factor)

`smoothed_opening_fraction`의 λ에 대한 기울기 dλ_s/dλ이다 (w = f/2).

    0 < λ < w: λ/(w(1 − w)),  w ≤ λ ≤ 1 − w: 1/(1 − w),  1 − w < λ < 1: (1 − λ)/(w(1 − w)),  밖: 0

f = 0이면 0 < λ < 1에서 1, 밖에서 0이다.
"""
function smoothed_opening_slope(fraction, smoothing_factor)
    if smoothing_factor == 0
        return 0 < fraction < 1 ? 1.0 : 0.0
    end
    width = smoothing_factor / 2
    if fraction <= 0 || fraction >= 1
        return 0.0
    elseif fraction < width
        return fraction / (width * (1 - width))
    elseif fraction <= 1 - width
        return 1 / (1 - width)
    end
    return (1 - fraction) / (width * (1 - width))
end

"""
    pressure_opening_area(rule, control_Pa, set_Pa)

제어 압력 p_c와 설정 압력 p_set에서 면적 S [m²]와 dS/dp_c를 반환한다.
"""
function pressure_opening_area(rule::PressureOpeningArea, control_Pa, set_Pa)
    if rule.table_area
        shifted_Pa = control_Pa - set_Pa + first(rule.pressure_table_Pa)
        area_m2, slope = table_value(rule.pressure_table_Pa, rule.area_table_m2, shifted_Pa, :nearest)
        if area_m2 < rule.leakage_area_m2
            return rule.leakage_area_m2, 0.0
        end
        return area_m2, slope
    end
    fraction = (control_Pa - set_Pa) / rule.range_Pa
    span_m2 = rule.maximum_area_m2 - rule.leakage_area_m2
    if rule.logistic
        smoothed = 1 / (1 + exp(-4 * (fraction - 0.5)))
        slope = span_m2 * 4 * smoothed * (1 - smoothed) / rule.range_Pa
    else
        smoothed = smoothed_opening_fraction(fraction, rule.smoothing_factor)
        # dS/dp_c = (S_max − S_leak) (dλ_s/dλ)/Δp_range, 상시 열림이면 부호가 바뀐다.
        slope = span_m2 * smoothed_opening_slope(fraction, rule.smoothing_factor) / rule.range_Pa
    end
    if rule.normally_open
        return rule.maximum_area_m2 - smoothed * span_m2, -slope
    end
    return rule.leakage_area_m2 + smoothed * span_m2, slope
end

"""
    pressure_opening_rule(; normally_open, parameterization=:linear, maximum_area_m2, leakage_area_m2, range_Pa,
        smoothing_factor=0.01, pressure_table_Pa, area_table_m2)

면적 규칙을 검사해 만든다. 검사: 0 < S_leak < S_max, Δp_range > 0, 0 ≤ f ≤ 1, 표 격자점 증가, 표 면적 > 0.
"""
function pressure_opening_rule(; normally_open, parameterization=:linear, maximum_area_m2, leakage_area_m2, range_Pa,
        smoothing_factor=0.01, pressure_table_Pa, area_table_m2)
    parameterization = liquid_choice(parameterization, :parameterization, (:linear, :area_table))
    leakage_area_m2, maximum_area_m2 = leakage_and_maximum_area(leakage_area_m2, maximum_area_m2)
    range_Pa = positive_valve_parameter(range_Pa, :pressure_range_Pa)
    smoothing_factor = smoothing_parameter(smoothing_factor)
    pressures_Pa = Float64[0.0, 1.0]
    areas_m2 = Float64[leakage_area_m2, maximum_area_m2]
    table_area = parameterization === :area_table
    if table_area
        pressures_Pa, areas_m2 = valve_table(pressure_table_Pa, area_table_m2, :area_table_m2)
        for value in areas_m2
            if value <= 0
                throw(ArgumentError("area_table_m2 must be positive"))
            end
        end
        maximum_area_m2 = maximum(areas_m2)
    end
    return PressureOpeningArea(normally_open, table_area, maximum_area_m2, leakage_area_m2, range_Pa,
        smoothing_factor, pressures_Pa, areas_m2)
end

"""
    PressureControlledValve(rule, control_ports, control_signs, reference_Pa, set_Pa, controlled_set,
        opening_dynamics, time_constant_s, port_count, flow)

압력 제어 밸브. 유량은 포트 1 (A)에서 포트 2 (B)로 흐른다. 제어 압력은

    p_c = Σ_k s_k p_(port k) − p_ref

이다 (예: 릴리프 차압 p_A − p_B, 포트 A 계기압 p_A − p_atm, 감압 p_B − p_atm, 보상 p_X − p_Y).
`controlled_set`이면 p_set은 입력 1 (Ps) [Pa]이다.
`opening_dynamics`이면 상태 S_dyn이 dS_dyn/dt = (S(p_c) − S_dyn)/τ를 따르고 유량은 S_dyn을 쓴다.
`lag_limit_Pa` > 0이면 (표 규칙만) 면적 대신 열림을 늦춘다: 상태 q는 압력 단위 열림이고
dq/dt = (clamp(p_c − p_set, 0, q_max) − q)/τ, S = T(q + p₁)이다. q_max = `lag_limit_Pa`.
0이면 면적을 늦춘다.
`flow`는 `LiquidOrificeFlow`, `HydraulicOrificeFlow`, 또는 국부 조임 (G, TL, MA, 2P)이다.
"""
struct PressureControlledValve{F} <: Component
    rule::PressureOpeningArea
    control_ports::Vector{Int}
    control_signs::Vector{Float64}
    reference_Pa::Float64
    set_Pa::Float64
    controlled_set::Bool
    opening_dynamics::Bool
    time_constant_s::Float64
    port_count::Int
    flow::F
    lag_limit_Pa::Float64
end

PressureControlledValve(rule, control_ports, control_signs, reference_Pa, set_Pa, controlled_set, opening_dynamics,
    time_constant_s, port_count, flow) = PressureControlledValve(rule, control_ports, control_signs, reference_Pa,
    set_Pa, controlled_set, opening_dynamics, time_constant_s, port_count, flow, 0.0)

const PressureValveRestriction = Union{LocalRestrictionG, LocalRestrictionTL, LocalRestrictionMA, LocalRestriction2P}

function with_domain_parameters(component::PressureControlledValve, port_parameters)
    flow = component.flow
    if flow isa PressureValveRestriction
        # 국부 조임은 A, B 두 포트 몫의 물성만 받는다.
        count = length(port_domains(flow))
        flow = with_domain_parameters(flow, port_parameters[1:count])
    else
        flow = flow_with_domain_parameters(flow, port_parameters)
    end
    return PressureControlledValve(component.rule, component.control_ports, component.control_signs,
        component.reference_Pa, component.set_Pa, component.controlled_set, component.opening_dynamics,
        component.time_constant_s, component.port_count, flow, component.lag_limit_Pa)
end

"""
    pressure_port_width(component)

포트 하나가 쓰는 절점 수다 (액체 1, 분야별 국부 조임은 포트 몫의 절점 수).
"""
pressure_port_width(::PressureControlledValve) = 1
pressure_port_width(component::PressureControlledValve{<:PressureValveRestriction}) =
    length(port_domains(component.flow)) ÷ 2

function port_domains(component::PressureControlledValve{LiquidOrificeFlow})
    return ntuple(_ -> IsothermalLiquid, component.port_count)
end

function port_domains(component::PressureControlledValve{HydraulicOrificeFlow})
    return ntuple(_ -> Hydraulic, component.port_count)
end

function port_domains(component::PressureControlledValve{<:PressureValveRestriction})
    domains, _ = single_port_layout(component.flow)
    return Tuple(Iterators.flatten(ntuple(_ -> domains, component.port_count)))
end

function port_node_suffixes(component::PressureControlledValve{<:PressureValveRestriction})
    _, suffixes = single_port_layout(component.flow)
    return Tuple(Iterators.flatten(ntuple(_ -> suffixes, component.port_count)))
end

component_internals(component::PressureControlledValve{<:PressureValveRestriction}) = component_internals(component.flow)
initial_internals(component::PressureControlledValve{<:PressureValveRestriction}) = initial_internals(component.flow)
component_inputs(component::PressureControlledValve) = component.controlled_set ? 1 : 0
component_states(component::PressureControlledValve) = component.opening_dynamics ? 1 : 0
is_linear(::PressureControlledValve) = false

function initial_states(component::PressureControlledValve)
    if component.opening_dynamics
        # 상시 닫힘은 누설 면적, 상시 열림은 최대 면적에서 시작한다. 열림을 늦추면 닫힌 열림 0에서 시작한다.
        rule = component.rule
        if component.lag_limit_Pa > 0
            return [0.0]
        end
        return [rule.normally_open ? rule.maximum_area_m2 : rule.leakage_area_m2]
    end
    return Float64[]
end

"""
    lagged_opening_limit(rule)

표 규칙의 열림 상한 q_max [Pa] (표 면적이 처음 최대가 되는 압력 − 첫 압력)이다.
"""
function lagged_opening_limit(rule::PressureOpeningArea)
    largest_m2 = maximum(rule.area_table_m2)
    index = findfirst(value -> value >= largest_m2, rule.area_table_m2)
    return rule.pressure_table_Pa[index] - first(rule.pressure_table_Pa)
end

"""
    restriction_view(component, view)

국부 조임이 쓰는 하위 보기 (포트 A, B의 절점과 내부 미지수)다. 포트가 둘이면 보기 그대로다.
"""
function restriction_view(component::PressureControlledValve, view)
    if component.port_count == 2
        return view
    end
    width = pressure_port_width(component)
    empty = 1:0
    return LocalView(view.nodes[1:2 * width], view.internals, empty, empty, empty, empty)
end

function limit_newton_step!(component::PressureControlledValve{<:PressureValveRestriction}, view, p, step)
    return limit_newton_step!(component.flow, restriction_view(component, view), p, step)
end

@inline function newton_step_scale(component::PressureControlledValve{<:PressureValveRestriction}, view, p, step)
    return newton_step_scale(component.flow, restriction_view(component, view), p, step)
end

"""
    control_pressure(component, view, point)

제어 압력 p_c = Σ s_k p_(port k) − p_ref [Pa]이다.
"""
function control_pressure(component::PressureControlledValve, view, point)
    width = pressure_port_width(component)
    total_Pa = -component.reference_Pa
    for (port, sign) in zip(component.control_ports, component.control_signs)
        total_Pa += sign * across(point, view, (port - 1) * width + 1)
    end
    return total_Pa
end

"""
    pressure_valve_area(component, view, point)

밸브 면적 S [m²]와 dS/dp_c를 반환한다. 열림 동역학이 있으면 S = S_dyn (상태)이고 기울기는 0이다.
"""
function pressure_valve_area(component::PressureControlledValve, view, point)
    if component.lag_limit_Pa > 0
        rule = component.rule
        area_m2, _ = table_value(rule.pressure_table_Pa, rule.area_table_m2,
            state(point, view, 1) + first(rule.pressure_table_Pa), :nearest)
        return max(area_m2, rule.leakage_area_m2), 0.0
    end
    if component.opening_dynamics
        return state(point, view, 1), 0.0
    end
    set_Pa = component.controlled_set ? input(point, view, 1) : component.set_Pa
    return pressure_opening_area(component.rule, control_pressure(component, view, point), set_Pa)
end

"""
    add_control_jacobian!(jacobian, component, view, row, value)

행 row에 ∂(값)/∂p_c = value를 제어 포트 압력 열로 나눠 더한다 (∂p_c/∂p_k = s_k).
"""
function add_control_jacobian!(jacobian, component::PressureControlledValve, view, row, value)
    width = pressure_port_width(component)
    for (port, sign) in zip(component.control_ports, component.control_signs)
        add_jacobian!(jacobian, row, port_node(view, (port - 1) * width + 1), sign * value)
    end
    return nothing
end

"""
    liquid_valve_flow_at(flow, area_m2, pressure_a_Pa, pressure_b_Pa)

액체 유량 설정으로 면적 S에서 유량과 (∂/∂p_A, ∂/∂p_B)를 반환한다.
"""
function liquid_valve_flow_at(flow::LiquidOrificeFlow, area_m2, pressure_a_Pa, pressure_b_Pa)
    return liquid_orifice_mass_flow(flow.fluid, area_m2, flow.port_area_m2, flow.discharge_coefficient,
        flow.critical_reynolds, flow.pressure_recovery, pressure_a_Pa, pressure_b_Pa)
end

function liquid_valve_flow_at(flow::HydraulicOrificeFlow, area_m2, pressure_a_Pa, pressure_b_Pa)
    return hydraulic_valve_flow_at(flow, area_m2, pressure_a_Pa, pressure_b_Pa)
end

# 면적 미분의 중앙 차분 상대 간격이다.
const AREA_DIFFERENCE_STEP = 1e-6

@inline function evaluate!(residual, jacobian, component::PressureControlledValve{<:Union{LiquidOrificeFlow,
        HydraulicOrificeFlow}}, view, point, mode)
    flow = component.flow
    pressure_a_Pa = across(point, view, 1)
    pressure_b_Pa = across(point, view, 2)
    area_m2, area_slope = pressure_valve_area(component, view, point)
    value, slope_a, slope_b = liquid_valve_flow_at(flow, area_m2, pressure_a_Pa, pressure_b_Pa)
    evaluate_liquid_flow!(residual, jacobian, view, value, slope_a, slope_b)
    if area_slope == 0 || jacobian isa NoJacobian
        return nothing
    end
    # 유량의 면적 미분 ∂ṁ/∂S는 중앙 차분으로 구한다. ∂ṁ/∂p_c = ∂ṁ/∂S dS/dp_c.
    step_m2 = AREA_DIFFERENCE_STEP * area_m2
    upper, _, _ = liquid_valve_flow_at(flow, area_m2 + step_m2, pressure_a_Pa, pressure_b_Pa)
    lower, _, _ = liquid_valve_flow_at(flow, area_m2 - step_m2, pressure_a_Pa, pressure_b_Pa)
    control_slope = (upper - lower) / (2 * step_m2) * area_slope
    add_control_jacobian!(jacobian, component, view, port_node(view, 1), control_slope)
    add_control_jacobian!(jacobian, component, view, port_node(view, 2), -control_slope)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::PressureControlledValve{<:PressureValveRestriction}, view,
        point, mode)
    sub_view = restriction_view(component, view)
    area_m2, area_slope = pressure_valve_area(component, view, point)
    evaluate!(residual, jacobian, fixed_area_restriction(component.flow, area_m2), sub_view, point, mode)
    if area_slope == 0 || jacobian isa NoJacobian
        return nothing
    end
    # 국부 조임 잔차의 면적 미분을 중앙 차분으로 구한다 (임시 잔차 벡터를 쓴다).
    step_m2 = AREA_DIFFERENCE_STEP * area_m2
    upper = zeros(length(residual))
    lower = zeros(length(residual))
    evaluate!(upper, NoJacobian(), fixed_area_restriction(component.flow, area_m2 + step_m2), sub_view, point, mode)
    evaluate!(lower, NoJacobian(), fixed_area_restriction(component.flow, area_m2 - step_m2), sub_view, point, mode)
    rows = vcat(collect(sub_view.nodes), collect(sub_view.internals))
    for row in rows
        if row == 0
            continue
        end
        derivative = (upper[row] - lower[row]) / (2 * step_m2) * area_slope
        add_control_jacobian!(jacobian, component, view, row, derivative)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::PressureControlledValve, view, point, mode)
    if !component.opening_dynamics
        return nothing
    end
    set_Pa = component.controlled_set ? input(point, view, 1) : component.set_Pa
    if component.lag_limit_Pa > 0
        target_Pa = min(max(control_pressure(component, view, point) - set_Pa, 0.0), component.lag_limit_Pa)
        dx[view.states[1]] = (target_Pa - state(point, view, 1)) / component.time_constant_s
        return nothing
    end
    target_m2, _ = pressure_opening_area(component.rule, control_pressure(component, view, point), set_Pa)
    dx[view.states[1]] = (target_m2 - state(point, view, 1)) / component.time_constant_s
    return nothing
end

"""
    pressure_controlled_valve(flow, rule; control, set_Pa, controlled_set=false, opening_dynamics=false,
        time_constant_s=0.1, port_count=2, atmospheric_pressure_Pa=101325)

제어 방식 `control`로 밸브를 만든다.

- `:differential`: p_c = p_A − p_B.
- `:port_a`: p_c = p_A − p_atm (계기압).
- `:port_b`: p_c = p_B − p_atm (계기압).
- `:xy`: p_c = p_X − p_Y (포트 3, 4).
"""
function pressure_controlled_valve(flow, rule; control, set_Pa, controlled_set=false, opening_dynamics=false,
        time_constant_s=0.1, port_count=2, atmospheric_pressure_Pa=101325)
    control = liquid_choice(control, :control, (:differential, :port_a, :port_b, :xy))
    set_Pa = valve_parameter(set_Pa, :set_pressure_Pa)
    controlled_set = liquid_flag(controlled_set, :controlled_set)
    opening_dynamics = liquid_flag(opening_dynamics, :opening_dynamics)
    time_constant_s = positive_valve_parameter(time_constant_s, :time_constant_s)
    atmospheric_pressure_Pa = valve_parameter(atmospheric_pressure_Pa, :atmospheric_pressure_Pa)
    ports = [1, 2]
    signs = [1.0, -1.0]
    reference_Pa = 0.0
    if control === :port_a
        ports = [1]
        signs = [1.0]
        reference_Pa = atmospheric_pressure_Pa
    elseif control === :port_b
        ports = [2]
        signs = [1.0]
        reference_Pa = atmospheric_pressure_Pa
    elseif control === :xy
        ports = [3, 4]
    end
    return PressureControlledValve(rule, ports, signs, reference_Pa, set_Pa, controlled_set, opening_dynamics,
        time_constant_s, port_count, flow)
end
