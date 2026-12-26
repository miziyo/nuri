# 압력 보상 유량 제어 밸브: Pressure-Compensated Flow Control Valve (IL, H)와 3-Way (IL, H).
# 오리피스 (입력 u로 면적)와 압력 보상 밸브를 묶는다. 보상 밸브는 오리피스 앞뒤 압력차를 설정값으로 유지한다.

"""
    CompensatedFlowValve(three_way, closed_position_m, travel_m, maximum_area_m2, leakage_area_m2, smoothing_factor,
        compensator, set_Pa, flow)

- 2방향 (포트 A, B): A → 보상 밸브 → 중간 압력 p_M → 오리피스 → B. 보상 밸브는 상시 열림이고 제어 압력은
  오리피스 차압 p_M − p_B다. 이 차례는 Simscape 기록에서 거꾸로 찾았다 (작업 175b): 차례가 바뀌면 오리피스에 쓰는
  밀도가 달라진다. p_M은 ṁ_comp(p_A, p_M) = ṁ_orifice(p_M, p_B)를 부품 안에서 푼다
  (`compensated_middle_pressure`). 회로망 미지수로 두면 보상 밸브 면적이 Δp_range 안에서 급히 바뀌어
  회로망 Newton이 p_M을 양 끝 사이로 튀기기 때문이다.
- 3방향 (포트 A, B, R): 오리피스 A → B, 보상 밸브 (릴리프) A → R. 상시 닫힘, 제어 압력 p_A − p_B.

오리피스 면적은 S = S_leak + λ_s (S_max − S_leak), λ = (u − u_closed)/Δu (`linear_opening_area`)다.
"""
struct CompensatedFlowValve{F} <: Component
    three_way::Bool
    closed_position_m::Float64
    travel_m::Float64
    maximum_area_m2::Float64
    leakage_area_m2::Float64
    smoothing_factor::Float64
    compensator::PressureOpeningArea
    set_Pa::Float64
    flow::F
end

function with_domain_parameters(component::CompensatedFlowValve, port_parameters)
    return CompensatedFlowValve(component.three_way, component.closed_position_m, component.travel_m,
        component.maximum_area_m2, component.leakage_area_m2, component.smoothing_factor, component.compensator,
        component.set_Pa, flow_with_domain_parameters(component.flow, port_parameters))
end

function port_domains(component::CompensatedFlowValve{LiquidOrificeFlow})
    return component.three_way ? (IsothermalLiquid, IsothermalLiquid, IsothermalLiquid) :
        (IsothermalLiquid, IsothermalLiquid)
end

function port_domains(component::CompensatedFlowValve{HydraulicOrificeFlow})
    return component.three_way ? (Hydraulic, Hydraulic, Hydraulic) : (Hydraulic, Hydraulic)
end

component_inputs(::CompensatedFlowValve) = 1
is_linear(::CompensatedFlowValve) = false

"""
    compensated_orifice_area(component, position_m)

입력 u [m]에서 오리피스 면적 S [m²]이다.
"""
function compensated_orifice_area(component::CompensatedFlowValve, position_m)
    return linear_opening_area(position_m - component.closed_position_m, component.travel_m,
        component.maximum_area_m2, component.leakage_area_m2, component.smoothing_factor)
end

"""
    compensator_flow(component, pressure_from, pressure_to, control_Pa)

보상 밸브 유량과 (∂/∂p_from, ∂/∂p_to, ∂/∂p_c)를 반환한다. ∂/∂p_c는 면적 중앙 차분이다.
"""
function compensator_flow(component::CompensatedFlowValve, pressure_from, pressure_to, control_Pa)
    area_m2, area_slope = pressure_opening_area(component.compensator, control_Pa, component.set_Pa)
    value, slope_from, slope_to = liquid_valve_flow_at(component.flow, area_m2, pressure_from, pressure_to)
    control_slope = 0.0
    if area_slope != 0
        step_m2 = AREA_DIFFERENCE_STEP * area_m2
        upper, _, _ = liquid_valve_flow_at(component.flow, area_m2 + step_m2, pressure_from, pressure_to)
        lower, _, _ = liquid_valve_flow_at(component.flow, area_m2 - step_m2, pressure_from, pressure_to)
        control_slope = (upper - lower) / (2 * step_m2) * area_slope
    end
    return value, slope_from, slope_to, control_slope
end

# 중간 압력 식 g(p_M) = ṁ_comp(p_A, p_M; p_c = p_M − p_B) − ṁ_orifice(p_M, p_B)와 (∂g/∂p_A, ∂g/∂p_M, ∂g/∂p_B),
# 그리고 오리피스 유량과 (∂/∂p_M, ∂/∂p_B)를 반환한다.
function compensated_balance(component::CompensatedFlowValve, orifice_area_m2, pressure_a, pressure_m, pressure_b)
    orifice, orifice_m, orifice_b = liquid_valve_flow_at(component.flow, orifice_area_m2, pressure_m, pressure_b)
    flow, flow_a, flow_m, flow_control = compensator_flow(component, pressure_a, pressure_m, pressure_m - pressure_b)
    return flow - orifice, flow_a, flow_m + flow_control - orifice_m, -flow_control - orifice_b, orifice, orifice_m,
        orifice_b
end

"""
    compensated_middle_pressure(component, orifice_area_m2, pressure_a, pressure_b)

g(p_M) = 0을 p_A와 p_B 사이에서 푼다. g(p_B)와 g(p_A)는 부호가 다르므로 (오리피스 또는 보상 밸브 유량만 남음)
근은 이 구간 안에 있다. Newton 걸음이 구간을 벗어나면 이분법을 쓴다.
"""
function compensated_middle_pressure(component::CompensatedFlowValve, orifice_area_m2, pressure_a, pressure_b)
    # p_A ≥ p_B이면 g(p_B) ≥ 0, g(p_A) ≤ 0이다. 역류면 두 끝이 바뀐다.
    positive_end = pressure_b
    negative_end = pressure_a
    if pressure_a < pressure_b
        positive_end = pressure_a
        negative_end = pressure_b
    end
    pressure_m = (pressure_a + pressure_b) / 2
    tolerance_Pa = 1e-12 * max(abs(pressure_a), abs(pressure_b), 1.0)
    for _ in 1:200
        balance, _, balance_m, _ = compensated_balance(component, orifice_area_m2, pressure_a, pressure_m,
            pressure_b)
        if balance == 0
            return pressure_m
        end
        if balance > 0
            positive_end = pressure_m
        else
            negative_end = pressure_m
        end
        if abs(positive_end - negative_end) <= tolerance_Pa
            return pressure_m
        end
        next_m = pressure_m - balance / balance_m
        lower = min(positive_end, negative_end)
        upper = max(positive_end, negative_end)
        if isfinite(next_m) && lower < next_m < upper
            if abs(next_m - pressure_m) <= tolerance_Pa
                return next_m
            end
            pressure_m = next_m
        else
            pressure_m = (positive_end + negative_end) / 2
        end
    end
    return pressure_m
end

"""
    compensated_two_way_flow(component, orifice_area_m2, pressure_a, pressure_b)

2방향 밸브의 유량 ṁ (A → B)과 (∂ṁ/∂p_A, ∂ṁ/∂p_B)다. 기울기는 음함수 정리로 구한다:
∂p_M/∂p_X = −(∂g/∂p_X)/(∂g/∂p_M), ∂ṁ/∂p_X = ∂ṁ_o/∂p_X + ∂ṁ_o/∂p_M ∂p_M/∂p_X (오리피스는 p_M과 p_B 사이에 있다).
"""
function compensated_two_way_flow(component::CompensatedFlowValve, orifice_area_m2, pressure_a, pressure_b)
    pressure_m = compensated_middle_pressure(component, orifice_area_m2, pressure_a, pressure_b)
    _, balance_a, balance_m, balance_b, orifice, orifice_m, orifice_b = compensated_balance(component,
        orifice_area_m2, pressure_a, pressure_m, pressure_b)
    middle_a = -balance_a / balance_m
    middle_b = -balance_b / balance_m
    return orifice, orifice_m * middle_a, orifice_b + orifice_m * middle_b
end

@inline function evaluate!(residual, jacobian, component::CompensatedFlowValve, view, point, mode)
    orifice_area_m2 = compensated_orifice_area(component, input(point, view, 1))
    pressure_a = across(point, view, 1)
    if component.three_way
        pressure_b = across(point, view, 2)
        pressure_r = across(point, view, 3)
        # 오리피스 A → B.
        value, slope_a, slope_b = liquid_valve_flow_at(component.flow, orifice_area_m2, pressure_a, pressure_b)
        add_path_flow!(residual, jacobian, view, 1, 2, value, slope_a, slope_b)
        # 보상 (릴리프) A → R, p_c = p_A − p_B.
        relief, relief_a, relief_r, relief_control = compensator_flow(component, pressure_a, pressure_r,
            pressure_a - pressure_b)
        add_path_flow!(residual, jacobian, view, 1, 3, relief, relief_a, relief_r)
        node_a = port_node(view, 1)
        node_b = port_node(view, 2)
        node_r = port_node(view, 3)
        add_jacobian!(jacobian, node_a, node_a, relief_control)
        add_jacobian!(jacobian, node_a, node_b, -relief_control)
        add_jacobian!(jacobian, node_r, node_a, -relief_control)
        add_jacobian!(jacobian, node_r, node_b, relief_control)
        return nothing
    end
    pressure_b = across(point, view, 2)
    value, slope_a, slope_b = compensated_two_way_flow(component, orifice_area_m2, pressure_a, pressure_b)
    add_path_flow!(residual, jacobian, view, 1, 2, value, slope_a, slope_b)
    return nothing
end

"""
    compensated_flow_valve(kind; three_way=false, closed_position_m=0, travel_m=5e-3, maximum_area_m2=8e-5,
        leakage_area_m2=1e-10, set_pressure_Pa=6e5, pressure_range_Pa=1e5, compensator_maximum_area_m2=1.2e-4,
        smoothing_factor=0.01, flow...)

압력 보상 유량 제어 밸브를 만든다. 검사: Δu, S_max, Δp_range > 0, 0 < S_leak < S_max.
"""
function compensated_flow_valve(kind; three_way=false, closed_position_m=0, travel_m=5e-3, maximum_area_m2=8e-5,
        leakage_area_m2=1e-10, set_pressure_Pa=6e5, pressure_range_Pa=1e5, compensator_maximum_area_m2=1.2e-4,
        smoothing_factor=0.01, flow...)
    closed_position_m = valve_parameter(closed_position_m, :closed_position_m)
    travel_m = positive_valve_parameter(travel_m, :travel_m)
    leakage_area_m2, maximum_area_m2 = leakage_and_maximum_area(leakage_area_m2, maximum_area_m2)
    smoothing_factor = smoothing_parameter(smoothing_factor)
    compensator = linear_pressure_rule(!three_way, compensator_maximum_area_m2, leakage_area_m2, pressure_range_Pa,
        smoothing_factor)
    largest_area_m2 = max(maximum_area_m2, compensator.maximum_area_m2)
    valve_flow = pressure_valve_flow(Val(kind), largest_area_m2; flow...)
    return CompensatedFlowValve(three_way, closed_position_m, travel_m, maximum_area_m2, leakage_area_m2,
        smoothing_factor, compensator, valve_parameter(set_pressure_Pa, :set_pressure_Pa), valve_flow)
end

"""
    PressureCompensatedFlowControlValveIL(; keywords...)

압력 보상 유량 제어 밸브 (IL), 포트 (A, B), 입력 u [m]. 키워드는 `compensated_flow_valve`와 IL 유량 키워드다.
"""
PressureCompensatedFlowControlValveIL(; keywords...) = compensated_flow_valve(:IL; keywords...)

"""
    PressureCompensatedThreeWayFlowControlValveIL(; keywords...)

3방향 압력 보상 유량 제어 밸브 (IL), 포트 (A, B, R), 입력 u [m].
"""
PressureCompensatedThreeWayFlowControlValveIL(; keywords...) = compensated_flow_valve(:IL; three_way=true, keywords...)

"""
    PressureCompensatedFlowControlValveH(; maximum_area_m2=5e-5, pressure_range_Pa=5e4, leakage_area_m2=1e-10,
        compensator_maximum_area_m2=1.5maximum_area_m2, smoothing_factor=0, keywords...)

압력 보상 유량 제어 밸브 (H). IL 구조와 식을 가정한다. 기본값은 Simscape 블록 매개변수표를 따른다.
보상기의 최대 면적은 오리피스 최대 면적의 1.5배다 (PC Simscape 비교, 작업 175).
"""
PressureCompensatedFlowControlValveH(; maximum_area_m2=5e-5, pressure_range_Pa=5e4, leakage_area_m2=1e-10,
    compensator_maximum_area_m2=1.5maximum_area_m2, smoothing_factor=0, keywords...) =
    compensated_flow_valve(:H; maximum_area_m2, pressure_range_Pa, leakage_area_m2, compensator_maximum_area_m2,
        smoothing_factor, keywords...)

"""
    PressureCompensatedThreeWayFlowControlValveH(; maximum_area_m2=1e-4, pressure_range_Pa=5e4,
        compensator_maximum_area_m2=1e-4, leakage_area_m2=1e-9, discharge_coefficient=0.6, smoothing_factor=0,
        keywords...)

3방향 압력 보상 유량 제어 밸브 (H). IL 구조와 식을 가정한다. 기본값은 Simscape 블록 매개변수표를 따른다.
"""
PressureCompensatedThreeWayFlowControlValveH(; maximum_area_m2=1e-4, pressure_range_Pa=5e4,
    compensator_maximum_area_m2=1e-4, leakage_area_m2=1e-9, discharge_coefficient=0.6, keywords...) =
    compensated_flow_valve(:H; three_way=true, maximum_area_m2, pressure_range_Pa, compensator_maximum_area_m2,
        leakage_area_m2, discharge_coefficient, smoothing_factor=0, keywords...)
