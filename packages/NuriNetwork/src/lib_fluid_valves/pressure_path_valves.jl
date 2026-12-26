# 경로가 여러 개인 압력 제어 밸브의 틀: 파일럿 체크, 카운터밸런스, 3방향 감압, 셔틀 밸브.
# 경로마다 자기 제어 압력 (포트 압력의 1차 결합)과 면적 규칙 (`PressureOpeningArea`)을 가진다.

"""
    PressureControl(ports, signs, reference_Pa, opening_part=nothing)

제어 압력 p_c = Σ_k s_k p_(port k) − p_ref + max(p_열림, 0) [Pa]의 정의다.
p_열림은 `opening_part` (다른 `PressureControl`)의 값이고 밸브를 열기만 한다. `nothing`이면 없다.
"""
struct PressureControl
    ports::Vector{Int}
    signs::Vector{Float64}
    reference_Pa::Float64
    opening_part::Union{Nothing, PressureControl}
end

PressureControl(ports, signs, reference_Pa) = PressureControl(ports, signs, reference_Pa, nothing)

"""
    PressurePath(port_from, port_to, control, rule, set_Pa)

포트 `port_from`에서 `port_to`로 흐르는 경로. 면적은 `pressure_opening_area(rule, p_c, p_set)`이다.
설정 압력이 입력이면 p_set = 입력 + set_Pa (set_Pa는 덧붙는 차이), 아니면 p_set = set_Pa다.
"""
struct PressurePath
    port_from::Int
    port_to::Int
    control::PressureControl
    rule::PressureOpeningArea
    set_Pa::Float64
end

"""
    PressurePathValve(paths, port_count, controlled_set, opening_dynamics, time_constant_s, flow, locate_kinks)

경로 여러 개의 압력 제어 밸브. `flow`는 `LiquidOrificeFlow`, `HydraulicOrificeFlow`, 또는 국부 조임 틀이다.
열림 동역학이 있으면 앞의 `lagged_paths`개 경로마다 상태 S_dyn,k가 dS_dyn/dt = (S_k − S_dyn,k)/τ를 따른다
(기본은 모든 경로). 나머지 경로는 지연 없이 바로 열린다.
`locate_kinks`가 참이면 열림 비 λ가 매끈하게 하기 이음점을 지나는 순간을 감시 함수로 찾아 적분 걸음을 그 점에 맞춘다.
"""
struct PressurePathValve{F} <: Component
    paths::Vector{PressurePath}
    port_count::Int
    controlled_set::Bool
    opening_dynamics::Bool
    time_constant_s::Float64
    flow::F
    locate_kinks::Bool
    lagged_paths::Int
end

PressurePathValve(paths, port_count, controlled_set, opening_dynamics, time_constant_s, flow, locate_kinks) =
    PressurePathValve(paths, port_count, controlled_set, opening_dynamics, time_constant_s, flow, locate_kinks,
        length(paths))

function with_domain_parameters(component::PressurePathValve, port_parameters)
    flow = component.flow
    if flow isa PressureValveRestriction
        count = length(port_domains(flow))
        flow = with_domain_parameters(flow, port_parameters[1:count])
    else
        flow = flow_with_domain_parameters(flow, port_parameters)
    end
    return PressurePathValve(component.paths, component.port_count, component.controlled_set,
        component.opening_dynamics, component.time_constant_s, flow, component.locate_kinks, component.lagged_paths)
end

"""
    path_port_width(component)

포트 하나의 절점 수다 (액체 1, 분야별은 국부 조임 포트 몫).
"""
path_port_width(::PressurePathValve) = 1
path_port_width(component::PressurePathValve{<:PressureValveRestriction}) = length(port_domains(component.flow)) ÷ 2

port_domains(component::PressurePathValve{LiquidOrificeFlow}) = ntuple(_ -> IsothermalLiquid, component.port_count)
port_domains(component::PressurePathValve{HydraulicOrificeFlow}) = ntuple(_ -> Hydraulic, component.port_count)

function port_domains(component::PressurePathValve{<:PressureValveRestriction})
    domains, _ = single_port_layout(component.flow)
    return Tuple(Iterators.flatten(ntuple(_ -> domains, component.port_count)))
end

function port_node_suffixes(component::PressurePathValve{<:PressureValveRestriction})
    _, suffixes = single_port_layout(component.flow)
    return Tuple(Iterators.flatten(ntuple(_ -> suffixes, component.port_count)))
end

function component_internals(component::PressurePathValve{<:PressureValveRestriction})
    return length(component.paths) * component_internals(component.flow)
end

function initial_internals(component::PressurePathValve{<:PressureValveRestriction})
    return repeat(initial_internals(component.flow), length(component.paths))
end

component_inputs(component::PressurePathValve) = component.controlled_set ? 1 : 0
component_states(component::PressurePathValve) = component.opening_dynamics ? component.lagged_paths : 0
is_linear(::PressurePathValve) = false

function initial_states(component::PressurePathValve)
    if !component.opening_dynamics
        return Float64[]
    end
    # 상시 닫힘 경로는 누설 면적, 상시 열림 경로는 최대 면적에서 시작한다.
    return [path.rule.normally_open ? path.rule.maximum_area_m2 : path.rule.leakage_area_m2
            for path in component.paths[1:component.lagged_paths]]
end

"""
    pressure_path_view(component, view, k)

경로 k의 국부 조임 하위 보기: 절점은 (port_from 절점들, port_to 절점들), 내부 미지수는 k번째 구간이다.
"""
function pressure_path_view(component::PressurePathValve, view, k)
    path = component.paths[k]
    width = path_port_width(component)
    from_nodes = view.nodes[(path.port_from - 1) * width + 1:path.port_from * width]
    to_nodes = view.nodes[(path.port_to - 1) * width + 1:path.port_to * width]
    count = component_internals(component.flow)
    first_internal = first(view.internals) + (k - 1) * count
    empty = 1:0
    return LocalView(vcat(from_nodes, to_nodes), first_internal:first_internal + count - 1, empty, empty, empty, empty)
end

function limit_newton_step!(component::PressurePathValve{<:PressureValveRestriction}, view, p, step)
    for k in eachindex(component.paths)
        limit_newton_step!(component.flow, pressure_path_view(component, view, k), p, step)
    end
    return nothing
end

function newton_step_scale(component::PressurePathValve{<:PressureValveRestriction}, view, p, step)
    scale = 1.0
    for k in eachindex(component.paths)
        scale = min(scale, newton_step_scale(component.flow, pressure_path_view(component, view, k), p, step))
    end
    return scale
end

"""
    path_control_pressure(component, control, view, point)

제어 압력 p_c [Pa]이다 (`PressureControl`).
"""
function path_control_pressure(component::PressurePathValve, control::PressureControl, view, point)
    width = path_port_width(component)
    total_Pa = -control.reference_Pa
    for (port, sign) in zip(control.ports, control.signs)
        total_Pa += sign * across(point, view, (port - 1) * width + 1)
    end
    if control.opening_part !== nothing
        total_Pa += max(path_control_pressure(component, control.opening_part, view, point), 0.0)
    end
    return total_Pa
end

"""
    path_target_area(component, k, view, point)

경로 k의 규칙 면적 S_k [m²]와 dS_k/dp_c를 반환한다 (열림 동역학 없이).
"""
function path_target_area(component::PressurePathValve, k, view, point)
    path = component.paths[k]
    set_Pa = path.set_Pa
    if component.controlled_set
        set_Pa += input(point, view, 1)
    end
    control_Pa = path_control_pressure(component, path.control, view, point)
    return pressure_opening_area(path.rule, control_Pa, set_Pa)
end

"""
    path_valve_area(component, k, view, point)

경로 k의 유량에 쓰는 면적과 dS/dp_c다. 열림 동역학이 있으면 상태 S_dyn,k이고 기울기는 0이다.
"""
function path_valve_area(component::PressurePathValve, k, view, point)
    if component.opening_dynamics && k <= component.lagged_paths
        return state(point, view, k), 0.0
    end
    return path_target_area(component, k, view, point)
end

"""
    add_path_control_jacobian!(jacobian, component, control, view, point, row, value)

행 row에 ∂(값)/∂p_c = value를 제어 포트 압력 열로 나눠 더한다.
"""
function add_path_control_jacobian!(jacobian, component::PressurePathValve, control::PressureControl, view, point, row, value)
    width = path_port_width(component)
    for (port, sign) in zip(control.ports, control.signs)
        add_jacobian!(jacobian, row, port_node(view, (port - 1) * width + 1), sign * value)
    end
    opening = control.opening_part
    if opening !== nothing && path_control_pressure(component, opening, view, point) > 0
        add_path_control_jacobian!(jacobian, component, opening, view, point, row, value)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::PressurePathValve{<:Union{LiquidOrificeFlow,
        HydraulicOrificeFlow}}, view, point, mode)
    flow = component.flow
    for k in eachindex(component.paths)
        path = component.paths[k]
        pressure_from = across(point, view, path.port_from)
        pressure_to = across(point, view, path.port_to)
        area_m2, area_slope = path_valve_area(component, k, view, point)
        value, slope_from, slope_to = liquid_valve_flow_at(flow, area_m2, pressure_from, pressure_to)
        add_path_flow!(residual, jacobian, view, path.port_from, path.port_to, value, slope_from, slope_to)
        if area_slope == 0 || jacobian isa NoJacobian
            continue
        end
        # ∂q/∂p_c = (∂q/∂S)(dS/dp_c). ∂q/∂S는 면적 중앙 차분이다.
        step_m2 = AREA_DIFFERENCE_STEP * area_m2
        upper, _, _ = liquid_valve_flow_at(flow, area_m2 + step_m2, pressure_from, pressure_to)
        lower, _, _ = liquid_valve_flow_at(flow, area_m2 - step_m2, pressure_from, pressure_to)
        control_slope = (upper - lower) / (2 * step_m2) * area_slope
        add_path_control_jacobian!(jacobian, component, path.control, view, point,
            port_node(view, path.port_from), control_slope)
        add_path_control_jacobian!(jacobian, component, path.control, view, point,
            port_node(view, path.port_to), -control_slope)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::PressurePathValve{<:PressureValveRestriction}, view, point,
        mode)
    for k in eachindex(component.paths)
        path = component.paths[k]
        sub_view = pressure_path_view(component, view, k)
        area_m2, area_slope = path_valve_area(component, k, view, point)
        # 국부 조임에는 밸브의 이음점 모드를 넘기지 않는다 (밸브 모드는 이음점 수일 뿐이다).
        evaluate!(residual, jacobian, fixed_area_restriction(component.flow, area_m2), sub_view, point, 0)
        if area_slope == 0 || jacobian isa NoJacobian
            continue
        end
        # 국부 조임 잔차의 면적 미분을 중앙 차분으로 구한다 (임시 잔차 벡터를 쓴다).
        step_m2 = AREA_DIFFERENCE_STEP * area_m2
        upper = zeros(length(residual))
        lower = zeros(length(residual))
        evaluate!(upper, NoJacobian(), fixed_area_restriction(component.flow, area_m2 + step_m2), sub_view, point,
            0)
        evaluate!(lower, NoJacobian(), fixed_area_restriction(component.flow, area_m2 - step_m2), sub_view, point,
            0)
        for row in vcat(collect(sub_view.nodes), collect(sub_view.internals))
            if row == 0
                continue
            end
            derivative = (upper[row] - lower[row]) / (2 * step_m2) * area_slope
            add_path_control_jacobian!(jacobian, component, path.control, view, point, row, derivative)
        end
    end
    return nothing
end

@inline function state_derivatives!(dx, component::PressurePathValve, view, point, mode)
    if !component.opening_dynamics
        return nothing
    end
    for k in 1:component.lagged_paths
        target_m2, _ = path_target_area(component, k, view, point)
        dx[view.states[k]] = (target_m2 - state(point, view, k)) / component.time_constant_s
    end
    return nothing
end

"""
    path_kink_count(rule)

면적 규칙의 열림 비 이음점 수다. 표 규칙은 없다 (0).
"""
path_kink_count(rule::PressureOpeningArea) =
    rule.table_area || rule.logistic ? 0 : length(opening_kink_points(rule.smoothing_factor))

function component_guards(component::PressurePathValve)
    if !component.locate_kinks
        return 0
    end
    return sum(path_kink_count(path.rule) for path in component.paths)
end

guard_directions(component::PressurePathValve) = ntuple(_ -> 0, component_guards(component))

"""
    guards!(g, component::PressurePathValve, view, point, mode)

경로마다 g = λ − λ_이음점이다. λ = (p_c − p_set)/Δp_range는 `pressure_opening_area`와 같은 열림 비다.
"""
@inline function guards!(g, component::PressurePathValve, view, point, mode)
    if !component.locate_kinks
        return nothing
    end
    index = 0
    for path in component.paths
        set_Pa = path.set_Pa
        if component.controlled_set
            set_Pa += input(point, view, 1)
        end
        if path.rule.table_area || path.rule.logistic
            continue
        end
        fraction = (path_control_pressure(component, path.control, view, point) - set_Pa) / path.rule.range_Pa
        index = write_opening_kink_guards!(g, view, index, fraction, path.rule.smoothing_factor)
    end
    return nothing
end

# 모드는 지난 이음점 수다. 식은 모드를 쓰지 않는다. 모드가 바뀌면 적분기가 그 점에서 다시 시작한다.
next_mode(component::PressurePathValve, mode, guard) = mode + 1

"""
    pressure_path_valve(kind, paths, port_count; set_pressure_control=:constant, opening_dynamics=false,
        time_constant_s=0.1, locate_kinks=false, lagged_paths=length(paths), flow...)

경로 목록으로 밸브를 만든다. `locate_kinks=true`는 열림 식 이음점에서 적분 걸음을 맞춘다 (`kink_guards!`). 유량 설정은 경로 규칙의 가장 큰 최대 면적으로 검사한다.
"""
function pressure_path_valve(kind, paths, port_count; set_pressure_control=:constant, opening_dynamics=false,
        time_constant_s=0.1, locate_kinks=false, lagged_paths=length(paths), flow...)
    set_pressure_control = liquid_choice(set_pressure_control, :set_pressure_control, (:constant, :controlled))
    opening_dynamics = liquid_flag(opening_dynamics, :opening_dynamics)
    time_constant_s = positive_valve_parameter(time_constant_s, :time_constant_s)
    locate_kinks = liquid_flag(locate_kinks, :locate_kinks)
    largest_area_m2 = maximum(path.rule.maximum_area_m2 for path in paths)
    valve_flow = pressure_valve_flow(Val(kind), largest_area_m2; flow...)
    return PressurePathValve(paths, port_count, set_pressure_control === :controlled, opening_dynamics,
        time_constant_s, valve_flow, locate_kinks, Int(lagged_paths))
end
