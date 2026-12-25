# 부품의 입력과 출력 신호를 회로망의 절점으로 바꿔, 센서에서 조절 부품으로 돌아오는 신호를 회로 식과 함께 푼다.

"""
    SignalPorts(component, input_ports, output_ports)

부품의 입력 `input_ports`와 출력 `output_ports` (번호 목록)를 신호 절점 (`PhysicalSignal`)에 잇는다.
포트 순서는 (부품의 포트, 입력 절점, 출력 절점)이다. 목록에 없는 입력은 그대로 블록의 입력이다.

센서의 출력이 신호 부품을 지나 같은 회로망의 입력으로 돌아오면 블록 사이의 대수 고리가 된다. 블록 밖에서 풀면 반복마다
회로망 전체를 여러 번 풀어야 한다. 신호를 절점으로 두면 Newton 한 번에 함께 풀린다.

- 입력 절점의 값 s를 부품 식의 u 자리에 넣는다: F(z; x, u = s, t) = 0.
- 출력마다 내부 미지수 하나와 식 s − h(z, x, u, t) = 0을 더한다. 내부 미지수는 신호 절점의 보존식을 채운다.

∂F/∂u와 ∂h/∂z는 차분으로 구한다. 차분의 오차는 Newton의 수렴 속도만 바꾸고 해는 바꾸지 않는다.
모드 (감시 함수)가 있는 부품에는 쓸 수 없다. 부품의 출력은 블록의 출력으로도 남는다.
"""
struct SignalPorts{C <: Component} <: Component
    component::C
    input_ports::Vector{Int}
    output_ports::Vector{Int}
    # 부품 식이 쓰는 행의 잔차를 담는 자리 (기준값과 시험값)와 출력의 시험값.
    residuals::NTuple{2, Vector{Float64}}
    outputs::NTuple{2, Vector{Float64}}

    function SignalPorts(component::C, input_ports, output_ports) where {C <: Component}
        if component_guards(component) > 0
            throw(ArgumentError("signal nodes do not support components with switching modes"))
        end
        check_signal_ports(input_ports, component_inputs(component), "input")
        check_signal_ports(output_ports, component_outputs(component), "output")
        rows = length(port_domains(component)) + component_internals(component)
        outputs = component_outputs(component)
        return new{C}(component, collect(Int, input_ports), collect(Int, output_ports),
            (zeros(rows), zeros(rows)), (zeros(outputs), zeros(outputs)))
    end
end

function check_signal_ports(ports, count, label)
    if !allunique(ports) || !all(port -> port in 1:count, ports)
        throw(ArgumentError("$label signal ports must be different numbers from 1 to $count"))
    end
    return nothing
end

base_port_count(wrapped::SignalPorts) = length(port_domains(wrapped.component))
signal_port_count(wrapped::SignalPorts) = length(wrapped.input_ports) + length(wrapped.output_ports)

port_domains(wrapped::SignalPorts) = (port_domains(wrapped.component)..., ntuple(_ -> PhysicalSignal, signal_port_count(wrapped))...)
port_node_suffixes(wrapped::SignalPorts) = (port_node_suffixes(wrapped.component)..., ntuple(_ -> "", signal_port_count(wrapped))...)
port_parameter_group(wrapped::SignalPorts, port) =
    port <= base_port_count(wrapped) ? port_parameter_group(wrapped.component, port) : 1
domain_parameter_source(wrapped::SignalPorts) = domain_parameter_source(wrapped.component)
component_states(wrapped::SignalPorts) = component_states(wrapped.component)
component_internals(wrapped::SignalPorts) = component_internals(wrapped.component) + length(wrapped.output_ports)
initial_internals(wrapped::SignalPorts) = [initial_internals(wrapped.component); zeros(length(wrapped.output_ports))]
initial_across(wrapped::SignalPorts) = initial_across(wrapped.component)
component_inputs(wrapped::SignalPorts) = component_inputs(wrapped.component) - length(wrapped.input_ports)
component_outputs(wrapped::SignalPorts) = component_outputs(wrapped.component)
is_linear(::SignalPorts) = false
has_state_dependent_coefficients(::SignalPorts) = true
initial_displacement_links(wrapped::SignalPorts) = initial_displacement_links(wrapped.component)
momentum_states(wrapped::SignalPorts) = momentum_states(wrapped.component)
state_output_range(wrapped::SignalPorts) = state_output_range(wrapped.component)

function with_domain_parameters(wrapped::SignalPorts, port_parameters)
    inner = with_domain_parameters(wrapped.component, port_parameters[1:base_port_count(wrapped)])
    return SignalPorts(inner, wrapped.input_ports, wrapped.output_ports)
end

derived_displacement_links(wrapped::SignalPorts, port_displacements) =
    derived_displacement_links(wrapped.component, port_displacements[1:base_port_count(wrapped)])
initial_states(wrapped::SignalPorts, port_displacements) =
    initial_states(wrapped.component, port_displacements[1:base_port_count(wrapped)])

# 번호 `index`의 값만 `change`만큼 바꿔 읽는 벡터. 0이면 그대로다.
struct ShiftedVector{V <: AbstractVector{Float64}} <: AbstractVector{Float64}
    values::V
    index::Int
    change::Float64
end
Base.size(shifted::ShiftedVector) = size(shifted.values)
Base.@propagate_inbounds Base.getindex(shifted::ShiftedVector, i::Int) =
    i == shifted.index ? shifted.values[i] + shifted.change : shifted.values[i]

# 부품이 볼 입력: 신호 절점에 이은 입력은 z에서, 나머지는 블록의 입력에서 읽는다. `shifted` 번 입력만 바꿔 읽을 수 있다.
struct SignalInputs{Z, U} <: AbstractVector{Float64}
    z::Z
    u::U
    view::LocalView
    first_node_port::Int
    input_ports::Vector{Int}
    count::Int
    shifted::Int
    change::Float64
end
Base.size(inputs::SignalInputs) = (inputs.count,)
function Base.getindex(inputs::SignalInputs, k::Int)
    place = findfirst(==(k), inputs.input_ports)
    value = if place === nothing
        before = count(<(k), inputs.input_ports)
        Float64(inputs.u[inputs.view.inputs[k - before]])
    else
        node_value(inputs.z, inputs.view, inputs.first_node_port + place - 1)
    end
    return k == inputs.shifted ? value + inputs.change : value
end

# 부품이 쓰는 행 (절점과 내부 식)만 담는 잔차. 전체 행 번호로 읽고 쓴다.
struct LocalRows
    rows::LocalView
    nodes::Int
    values::Vector{Float64}
end
function local_row(local_rows::LocalRows, row)
    internals = local_rows.rows.internals
    if row in internals
        return local_rows.nodes + row - first(internals) + 1
    end
    return findfirst(==(row), local_rows.rows.nodes)::Int
end
Base.getindex(local_rows::LocalRows, row::Int) = local_rows.values[local_row(local_rows, row)]
Base.setindex!(local_rows::LocalRows, value, row::Int) = (local_rows.values[local_row(local_rows, row)] = value)

function inner_view(wrapped::SignalPorts, view)
    base_nodes = view.nodes[1:base_port_count(wrapped)]
    base_internals = first(view.internals):last(view.internals)-length(wrapped.output_ports)
    return LocalView(base_nodes, base_internals, view.states, 1:component_inputs(wrapped.component), view.outputs, view.guards)
end

function inner_point(wrapped::SignalPorts, view, point; shifted_input=0, change=0.0)
    inputs = SignalInputs(point.z, point.u, view, base_port_count(wrapped) + 1, wrapped.input_ports,
        component_inputs(wrapped.component), shifted_input, change)
    return NetworkPoint(point.z, point.x, inputs, point.t)
end

# 차분 간격. 작은 값 (예: 밸브 면적 1e-8 m²)과 큰 값 (압력 1e5 Pa)에서 모두 반올림보다 크다.
signal_difference(value) = 1e-7 * max(abs(value), 1e-2)

function evaluate!(residual, jacobian, wrapped::SignalPorts, view, point, mode)
    component = wrapped.component
    base_view = inner_view(wrapped, view)
    base_point = inner_point(wrapped, view, point)
    evaluate!(residual, jacobian, component, base_view, base_point, mode)
    add_input_derivatives!(jacobian, wrapped, view, base_view, point, mode)

    # 출력 신호: s − h = 0. 내부 미지수가 신호 절점의 보존식을 채운다.
    values, _ = wrapped.outputs
    read_signal_outputs!(values, wrapped, base_view, base_point, mode)
    first_output_node = base_port_count(wrapped) + length(wrapped.input_ports)
    first_output_row = last(base_view.internals)
    for (j, output) in enumerate(wrapped.output_ports)
        row = first_output_row + j
        node_port = first_output_node + j
        residual[row] += across(point, view, node_port) - values[output]
        add_jacobian!(jacobian, row, port_node(view, node_port), 1.0)
        add_flow!(residual, view, node_port, point.z[row])
        add_jacobian!(jacobian, port_node(view, node_port), row, 1.0)
    end
    add_output_derivatives!(jacobian, wrapped, view, base_view, point, mode)
    return nothing
end

function read_signal_outputs!(values, wrapped, base_view, base_point, mode)
    # 출력 목록만 쓰는 자리이므로 출력 번호를 1부터 다시 센다.
    view = LocalView(base_view.nodes, base_view.internals, base_view.states, base_view.inputs, 1:length(values), base_view.guards)
    component_outputs!(values, wrapped.component, view, base_point, mode)
    return nothing
end

add_input_derivatives!(::NoJacobian, wrapped, view, base_view, point, mode) = nothing
add_output_derivatives!(::NoJacobian, wrapped, view, base_view, point, mode) = nothing

# ∂F/∂s = ∂F/∂u.
function add_input_derivatives!(jacobian, wrapped, view, base_view, point, mode)
    if isempty(wrapped.input_ports)
        return nothing
    end
    base_rows, trial_rows = map(values -> LocalRows(base_view, base_port_count(wrapped), values), wrapped.residuals)
    fill!(base_rows.values, 0.0)
    evaluate!(base_rows, NoJacobian(), wrapped.component, base_view, inner_point(wrapped, view, point), mode)
    for (k, input_port) in enumerate(wrapped.input_ports)
        column = port_node(view, base_port_count(wrapped) + k)
        change = signal_difference(across(point, view, base_port_count(wrapped) + k))
        trial_point = inner_point(wrapped, view, point; shifted_input=input_port, change)
        fill!(trial_rows.values, 0.0)
        evaluate!(trial_rows, NoJacobian(), wrapped.component, base_view, trial_point, mode)
        for (rows, first_place) in ((base_view.nodes, 0), (base_view.internals, length(base_view.nodes)))
            for (i, row) in enumerate(rows)
                slope = (trial_rows.values[first_place + i] - base_rows.values[first_place + i]) / change
                if slope != 0
                    add_jacobian!(jacobian, row, column, slope)
                end
            end
        end
    end
    return nothing
end

# ∂(s − h)/∂z = −∂h/∂z. 부품의 절점, 내부 미지수, 입력 절점만 바꿔 본다.
function add_output_derivatives!(jacobian, wrapped, view, base_view, point, mode)
    if isempty(wrapped.output_ports)
        return nothing
    end
    values, trial_values = wrapped.outputs
    input_nodes = view.nodes[base_port_count(wrapped) .+ (1:length(wrapped.input_ports))]
    for column in unique!([base_view.nodes; base_view.internals; input_nodes])
        if column == 0
            continue
        end
        change = signal_difference(point.z[column])
        trial_point = NetworkPoint(ShiftedVector(point.z, column, change), point.x, point.u, point.t)
        read_signal_outputs!(trial_values, wrapped, base_view, inner_point(wrapped, view, trial_point), mode)
        for (j, output) in enumerate(wrapped.output_ports)
            slope = (trial_values[output] - values[output]) / change
            if slope != 0
                add_jacobian!(jacobian, last(base_view.internals) + j, column, -slope)
            end
        end
    end
    return nothing
end

function time_derivative!(residual_rate, wrapped::SignalPorts, view, point, mode)
    return time_derivative!(residual_rate, wrapped.component, inner_view(wrapped, view), inner_point(wrapped, view, point), mode)
end

function state_derivatives!(dx, wrapped::SignalPorts, view, point, mode)
    return state_derivatives!(dx, wrapped.component, inner_view(wrapped, view), inner_point(wrapped, view, point), mode)
end

function component_outputs!(y, wrapped::SignalPorts, view, point, mode)
    return component_outputs!(y, wrapped.component, inner_view(wrapped, view), inner_point(wrapped, view, point), mode)
end

state_component_outputs!(y, wrapped::SignalPorts, view, point, mode) =
    state_component_outputs!(y, wrapped.component, inner_view(wrapped, view), point, mode)

function newton_step_scale(wrapped::SignalPorts, view, point, step)
    scale = newton_step_scale(wrapped.component, inner_view(wrapped, view), inner_point(wrapped, view, point), step)
    for (k, input_port) in enumerate(wrapped.input_ports)
        node = port_node(view, base_port_count(wrapped) + k)
        scale = min(scale, input_step_scale(wrapped.component, input_port, point.z[node], step[node]))
    end
    return scale
end

"""
    input_step_scale(component, input_port, value, step)

절점에 이은 입력 신호의 갱신 value − s step의 걸음 비율 s다. 기본값 1은 한도가 없다는 뜻이다.
"""
input_step_scale(::Component, input_port, value, step) = 1.0

# 절점에 이은 입력 신호의 시작값. 기본은 절점의 시작값 그대로다.
input_start(::Component, input_port, value) = value
# 신호 부품의 시작값 (예: 1)은 면적의 크기와 상관이 없으므로 쓰지 않는다.
input_start(component::MixtureComponent{LocalRestrictionMA}, input_port, value) = restriction_start_area(component.base)

# 압력 조절기가 여닫는 밸브는 압력이 조금만 바뀌어도 완전히 열리거나 닫힌다. 한 걸음에 실제 면적을 3배 넘게 키우지 않고
# 1/3보다 작게 줄이지 않는다. 닫힌 밸브는 최대 면적의 1/10000부터 연다.
const VALVE_AREA_STEP_RATIO = 3.0

function input_step_scale(component::MixtureComponent{LocalRestrictionMA}, input_port, value, step)
    base = component.base
    area_m2 = clamp(value, base.minimum_area_m2, base.maximum_area_m2)
    smallest_m2 = restriction_start_area(base)
    trial = value - step
    upper = max(VALVE_AREA_STEP_RATIO * area_m2, smallest_m2)
    lower = area_m2 / VALVE_AREA_STEP_RATIO
    if trial > upper && upper < base.maximum_area_m2
        return (value - upper) / step
    elseif trial < lower && lower > smallest_m2
        return min(1.0, (value - lower) / step)
    end
    return 1.0
end

function limit_newton_step!(wrapped::SignalPorts, view, point, step)
    return limit_newton_step!(wrapped.component, inner_view(wrapped, view), inner_point(wrapped, view, point), step)
end

# 신호가 0에서 시작하면 압력 비처럼 나누는 신호 부품의 식이 정해지지 않는다. 그래서 공칭값의 출력에서 시작한다.
function refine_starts!(z, wrapped::SignalPorts, view, point, mode)
    for (k, input_port) in enumerate(wrapped.input_ports)
        node = port_node(view, base_port_count(wrapped) + k)
        if node != 0
            z[node] = input_start(wrapped.component, input_port, z[node])
        end
    end
    refine_starts!(z, wrapped.component, inner_view(wrapped, view), inner_point(wrapped, view, point), mode)
    values, _ = wrapped.outputs
    read_signal_outputs!(values, wrapped, inner_view(wrapped, view), inner_point(wrapped, view, point), mode)
    for (j, output) in enumerate(wrapped.output_ports)
        node = port_node(view, base_port_count(wrapped) + length(wrapped.input_ports) + j)
        if node != 0 && isfinite(values[output])
            z[node] = values[output]
        end
    end
    return nothing
end

has_delays(wrapped::SignalPorts) = has_delays(wrapped.component)
forget_component_history!(wrapped::SignalPorts) = forget_component_history!(wrapped.component)

function record_component_history!(wrapped::SignalPorts, view, point, mode, new_segment)
    return record_component_history!(wrapped.component, inner_view(wrapped, view), inner_point(wrapped, view, point), mode, new_segment)
end
