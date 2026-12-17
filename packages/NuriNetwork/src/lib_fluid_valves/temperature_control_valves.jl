# 온도로 열리고 닫히는 밸브: Temperature Control Valve (G, TL, MA).
# 감지 온도 T_S가 작동 온도 T_act에서 T_act + ΔT_range까지 바뀌는 동안 면적이 S_leak와 S_max 사이를 움직인다.
# 면적 규칙은 압력 제어 밸브의 `PressureOpeningArea`를 온도 단위 [K]로 그대로 쓴다.

"""
    TemperatureControlledValve(rule, activation_K, sensing, sensor_dynamics, time_constant_s, initial_sensor_K, flow)

분야별 국부 조임 `flow` (G, TL, MA)의 면적을 감지 온도 T_S로 정한다.

- 면적: T̂ = (T_S − T_act)/ΔT_range, 열림 (`:opens_above`) S = S_leak + T̂_s (S_max − S_leak),
  닫힘 (`:closes_above`) S = S_max − T̂_s (S_max − S_leak).
- 감지 대상 온도 T_in: `:inlet`이면 (T_A + T_B)/2, `:fluid_port`이면 같은 분야 감지 포트 T의 온도,
  `:thermal_port`이면 열 포트 T의 온도다. 감지 포트에는 흐름이 없다.
- `sensor_dynamics`이면 상태 T_S가 dT_S/dt = (T_in − T_S)/τ를 따른다. 아니면 T_S = T_in이다.
"""
struct TemperatureControlledValve{R} <: Component
    rule::PressureOpeningArea
    activation_K::Float64
    sensing::Symbol
    sensor_dynamics::Bool
    time_constant_s::Float64
    initial_sensor_K::Float64
    flow::R
end

const TemperatureValveRestriction = Union{LocalRestrictionG, LocalRestrictionTL, LocalRestrictionMA}

function with_domain_parameters(component::TemperatureControlledValve, port_parameters)
    count = length(port_domains(component.flow))
    return TemperatureControlledValve(component.rule, component.activation_K, component.sensing,
        component.sensor_dynamics, component.time_constant_s, component.initial_sensor_K,
        with_domain_parameters(component.flow, port_parameters[1:count]))
end

# 감지 포트의 분야와 절점 이름이다.
function sensing_port_layout(component::TemperatureControlledValve)
    if component.sensing === :fluid_port
        return single_port_layout(component.flow)
    elseif component.sensing === :thermal_port
        return (Thermal,), ("",)
    end
    return (), ()
end

function port_domains(component::TemperatureControlledValve)
    domains, _ = sensing_port_layout(component)
    return (port_domains(component.flow)..., domains...)
end

function port_node_suffixes(component::TemperatureControlledValve)
    _, suffixes = sensing_port_layout(component)
    return (port_node_suffixes(component.flow)..., suffixes...)
end

component_internals(component::TemperatureControlledValve) = component_internals(component.flow)
initial_internals(component::TemperatureControlledValve) = initial_internals(component.flow)
component_states(component::TemperatureControlledValve) = component.sensor_dynamics ? 1 : 0
initial_states(component::TemperatureControlledValve) =
    component.sensor_dynamics ? [component.initial_sensor_K] : Float64[]
is_linear(::TemperatureControlledValve) = false

# 유체 포트 하나가 쓰는 절점 수다.
temperature_port_width(component::TemperatureControlledValve) = length(port_domains(component.flow)) ÷ 2

"""
    temperature_restriction_view(component, view)

국부 조임이 쓰는 하위 보기 (포트 A, B의 절점과 내부 미지수)다. 감지 포트가 없으면 보기 그대로다.
"""
function temperature_restriction_view(component::TemperatureControlledValve, view)
    if component.sensing === :inlet
        return view
    end
    count = 2 * temperature_port_width(component)
    empty = 1:0
    return LocalView(view.nodes[1:count], view.internals, empty, empty, empty, empty)
end

function limit_newton_step!(component::TemperatureControlledValve, view, p, step)
    return limit_newton_step!(component.flow, temperature_restriction_view(component, view), p, step)
end

@inline function newton_step_scale(component::TemperatureControlledValve, view, p, step)
    return newton_step_scale(component.flow, temperature_restriction_view(component, view), p, step)
end

"""
    sensed_temperature_indices(component)

감지 대상 온도 T_in이 쓰는 절점 번호 두 개다 (무게 ½씩, 감지 포트면 같은 번호 두 번).
유체 포트 k의 온도 절점은 (k − 1) w + 2번째 절점이다 (w는 포트 몫의 절점 수).
"""
function sensed_temperature_indices(component::TemperatureControlledValve)
    width = temperature_port_width(component)
    if component.sensing === :inlet
        return 2, width + 2
    elseif component.sensing === :fluid_port
        return 2 * width + 2, 2 * width + 2
    end
    return 2 * width + 1, 2 * width + 1
end

# T_in [K] = 두 절점 온도의 평균이다.
function inlet_temperature(component::TemperatureControlledValve, view, point)
    first_index, second_index = sensed_temperature_indices(component)
    return (across(point, view, first_index) + across(point, view, second_index)) / 2
end

"""
    temperature_valve_area(component, view, point)

밸브 면적 S [m²]와 dS/dT_in을 반환한다. 감지 동역학이 있으면 T_S는 상태이고 기울기는 0이다.
"""
function temperature_valve_area(component::TemperatureControlledValve, view, point)
    if component.sensor_dynamics
        area_m2, _ = pressure_opening_area(component.rule, state(point, view, 1), component.activation_K)
        return area_m2, 0.0
    end
    return pressure_opening_area(component.rule, inlet_temperature(component, view, point), component.activation_K)
end

@inline function evaluate!(residual, jacobian, component::TemperatureControlledValve, view, point, mode)
    sub_view = temperature_restriction_view(component, view)
    area_m2, area_slope = temperature_valve_area(component, view, point)
    evaluate!(residual, jacobian, fixed_area_restriction(component.flow, area_m2), sub_view, point, mode)
    if area_slope == 0 || jacobian isa NoJacobian
        return nothing
    end
    # 국부 조임 잔차의 면적 미분을 중앙 차분으로 구한다. ∂/∂T_in을 감지 온도 열에 반씩 나눈다.
    step_m2 = AREA_DIFFERENCE_STEP * area_m2
    upper = zeros(length(residual))
    lower = zeros(length(residual))
    evaluate!(upper, NoJacobian(), fixed_area_restriction(component.flow, area_m2 + step_m2), sub_view, point, mode)
    evaluate!(lower, NoJacobian(), fixed_area_restriction(component.flow, area_m2 - step_m2), sub_view, point, mode)
    first_index, second_index = sensed_temperature_indices(component)
    for row in Iterators.flatten((sub_view.nodes, sub_view.internals))
        if row == 0
            continue
        end
        derivative = (upper[row] - lower[row]) / (2 * step_m2) * area_slope
        add_jacobian!(jacobian, row, port_node(view, first_index), derivative / 2)
        add_jacobian!(jacobian, row, port_node(view, second_index), derivative / 2)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::TemperatureControlledValve, view, point, mode)
    if !component.sensor_dynamics
        return nothing
    end
    dx[view.states[1]] = (inlet_temperature(component, view, point) - state(point, view, 1)) /
        component.time_constant_s
    return nothing
end

"""
    temperature_control_valve(R; valve_operation=:opens_above, temperature_sensing=:inlet, activation_temperature_K=330,
        temperature_range_K=8, sensor_time_constant_s=1.5, initial_sensor_temperature_K=293.15,
        maximum_area_m2=1e-4, leakage_fraction=1e-6, smoothing_factor=0.01, port_area_m2=0.01,
        discharge_coefficient=0.64, laminar_pressure_ratio=0.999, critical_reynolds=150, pressure_recovery=true)

분야 R의 온도 제어 밸브를 만든다. τ = 0이면 감지 동역학이 없다. 누설 면적은 `leakage_fraction` S_max다.
검사: ΔT_range > 0, τ ≥ 0, S_max < 포트 면적, 0 < 누설 비 < 1.
"""
function temperature_control_valve(::Type{R}; valve_operation=:opens_above, temperature_sensing=:inlet,
        activation_temperature_K=330, temperature_range_K=8, sensor_time_constant_s=1.5,
        initial_sensor_temperature_K=293.15, maximum_area_m2=1e-4, leakage_fraction=1e-6, smoothing_factor=0.01,
        port_area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999, critical_reynolds=150,
        pressure_recovery=true) where {R}
    valve_operation = liquid_choice(valve_operation, :valve_operation, (:opens_above, :closes_above))
    sensing = liquid_choice(temperature_sensing, :temperature_sensing, (:inlet, :fluid_port, :thermal_port))
    activation_K = positive_valve_parameter(activation_temperature_K, :activation_temperature_K)
    time_constant_s = nonnegative_valve_parameter(sensor_time_constant_s, :sensor_time_constant_s)
    initial_sensor_K = positive_valve_parameter(initial_sensor_temperature_K, :initial_sensor_temperature_K)
    maximum_area_m2 = positive_valve_parameter(maximum_area_m2, :maximum_area_m2)
    leakage_fraction = positive_valve_parameter(leakage_fraction, :leakage_fraction)
    if leakage_fraction >= 1
        throw(ArgumentError("leakage_fraction must be less than 1"))
    end
    rule = pressure_opening_rule(; normally_open=valve_operation === :closes_above, maximum_area_m2,
        leakage_area_m2=leakage_fraction * maximum_area_m2, range_Pa=temperature_range_K, smoothing_factor,
        pressure_table_Pa=[0, 1], area_table_m2=[1, 2])
    flow = domain_restriction_template(R; port_area_m2, discharge_coefficient, laminar_pressure_ratio,
        critical_reynolds, pressure_recovery, largest_area_m2=maximum_area_m2)
    return TemperatureControlledValve(rule, activation_K, sensing, time_constant_s > 0, max(time_constant_s, 0.0),
        initial_sensor_K, flow)
end

"""
    TemperatureControlValveG(; valve_operation=:opens_above, temperature_sensing=:inlet, activation_temperature_K=330,
        temperature_range_K=8, sensor_time_constant_s=1.5, maximum_area_m2=1e-4, leakage_fraction=1e-6, ...)

기체 온도 제어 밸브 (Temperature Control Valve (G))다. 면적 매개변수화만 쓴다. 키워드는 `temperature_control_valve`와 같다.
"""
TemperatureControlValveG(; kwargs...) = temperature_control_valve(LocalRestrictionG; kwargs...)

"""
    TemperatureControlValveTL(; valve_operation=:opens_above, temperature_sensing=:inlet, activation_temperature_K=330,
        temperature_range_K=8, sensor_time_constant_s=1.5, maximum_area_m2=1e-4, leakage_fraction=1e-6, ...)

열 액체 온도 제어 밸브 (Temperature Control Valve (TL))다. 문서의 누설 면적 1e-10 m²는 누설 비 1e-6이다.
"""
TemperatureControlValveTL(; kwargs...) = temperature_control_valve(LocalRestrictionTL; kwargs...)

"""
    TemperatureControlValveMA(; valve_operation=:opens_above, temperature_sensing=:inlet, activation_temperature_K=330,
        temperature_range_K=8, sensor_time_constant_s=1.5, maximum_area_m2=1e-4, leakage_fraction=1e-6, ...)

습공기 온도 제어 밸브 (Temperature Control Valve (MA))다. 면적 매개변수화만 쓴다.
"""
TemperatureControlValveMA(; kwargs...) = temperature_control_valve(LocalRestrictionMA; kwargs...)
