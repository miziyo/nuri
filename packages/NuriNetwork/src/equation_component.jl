# 사용자가 식을 글로 적어 만드는 회로망 부품이다. Simscape의 사용자 부품 (.ssc)과 같은 일을 한다.

"""
    PhysicalSignal

회로망 안의 신호 분야다. 위치량 e = 신호 값, 흐름량은 늘 0이다. 신호를 내보내는 부품 하나가 값을 정하고
받는 부품은 값을 읽기만 한다. 값을 회로 식과 함께 풀기 때문에 신호가 도는 대수 고리도 반복 없이 풀린다.
"""
struct PhysicalSignal <: Domain end

"""
    CustomDomain

이름만 다른 일반 분야다. 위치량 e와 흐름량 q의 뜻은 식을 적는 사람이 정한다 (예: 화학 퍼텐셜과 몰 유량).
이름이 다른 분야는 서로 이을 수 없다.
"""
struct CustomDomain{name} <: Domain end

# 포트 종류 => (분야 타입, 위치량 이름, 흐름량 이름, 절점 꼬리)의 모음. 이름은 Simscape 분야의 변수 이름이다.
const EQUATION_PORT_KINDS = Dict(
    "electrical" => ((Electrical, "v", "i", ""),),
    "translational" => ((MechanicalTranslational, "v", "f", ""),),
    "translational_position" => ((MechanicalTranslationalPB, "v", "f", ""),),
    "rotational" => ((MechanicalRotational, "w", "t", ""),),
    "rotational_angle" => ((MechanicalRotationalAB, "w", "t", ""),),
    "thermal" => ((Thermal, "T", "Q", ""),),
    "magnetic" => ((Magnetic, "mmf", "phi", ""),),
    "hydraulic" => ((Hydraulic, "p", "q", ""),),
    "isothermal_liquid" => ((IsothermalLiquid, "p", "mdot", ""),),
    "thermal_liquid" => ((ThermalLiquid, "p", "mdot", ""), (ThermalLiquidEnergy, "T", "Phi", THERMAL_LIQUID_ENERGY_SUFFIX)),
    "gas" => ((Gas, "p", "mdot", ""), (GasEnergy, "T", "Phi", THERMAL_LIQUID_ENERGY_SUFFIX)),
    "two_phase" => ((TwoPhase, "p", "mdot", ""), (TwoPhaseEnergy, "u", "Phi", TWO_PHASE_ENERGY_SUFFIX)),
    # Simscape 습공기 분야의 변수 다섯을 모두 쓴다. 미량 기체와 물방울이 있는 습공기 부품에만 이을 수 있다.
    "moist_air_mixture" => ((MixtureAir, "p", "mdot", ""), (MixtureAirEnergy, "T", "Phi", THERMAL_LIQUID_ENERGY_SUFFIX),
        (MixtureAirWater, "x_w", "mdot_w", MOIST_AIR_WATER_SUFFIX),
        (MixtureAirTraceGas, "x_g", "mdot_g", MOIST_AIR_TRACE_GAS_SUFFIX),
        (MixtureAirDroplets, "r_d", "mdot_d", MOIST_AIR_DROPLET_SUFFIX)),
    # 습기와 미량 기체를 더하고 빼는 원천 포트 (S). 압력이 없다.
    "moist_air_mixture_source" => ((MixtureSourceEnergy, "T", "Phi", ""),
        (MixtureSourceWater, "x_w", "mdot_w", MOIST_AIR_WATER_SUFFIX),
        (MixtureSourceTraceGas, "x_g", "mdot_g", MOIST_AIR_TRACE_GAS_SUFFIX),
        (MixtureSourceDroplets, "r_d", "mdot_d", MOIST_AIR_DROPLET_SUFFIX)),
    "signal_in" => ((PhysicalSignal, "", "", ""),),
    "signal_out" => ((PhysicalSignal, "", "", ""),),
)

"""
    EquationPort(name, domain, across_name, flow_name, suffix, drives_signal)

식 부품의 포트 하나다. 유체 포트는 질량 쪽과 에너지 쪽이 따로 한 줄씩이다.
"""
struct EquationPort
    domain::Type
    across_name::String
    flow_name::String
    suffix::String
    drives_signal::Bool
    group::Int      # 적은 차례의 포트 번호. 유체 포트의 여러 줄은 번호가 같다.
end

function equation_ports(texts)
    ports = EquationPort[]
    for (group, text) in enumerate(texts)
        parts = text isa AbstractString ? strip.(split(text, ":")) : String[]
        if length(parts) != 2 || any(isempty, parts)
            throw(ArgumentError("port $(repr(text)) must look like \"p: electrical\""))
        end
        name, kind = parts
        if startswith(kind, "custom ")
            push!(ports, EquationPort(CustomDomain{Symbol(strip(kind[8:end]))}, "$name.e", "$name.q", "", false, group))
            continue
        elseif !haskey(EQUATION_PORT_KINDS, kind)
            kinds = join(sort!(collect(keys(EQUATION_PORT_KINDS))), ", ")
            throw(ArgumentError("port kind $kind must be \"custom <name>\" or one of $kinds"))
        end
        for (domain, across, flow, suffix) in EQUATION_PORT_KINDS[kind]
            is_signal = domain === PhysicalSignal
            push!(ports, EquationPort(domain, is_signal ? name : "$name.$across", is_signal ? "" : "$name.$flow", suffix,
                kind == "signal_out", group))
        end
    end
    return ports
end

"""
    EquationComponent(; ports, equations, parameters, states, variables, definitions, flows, inputs, outputs,
        modes, transitions, separate_fluids)

식을 글로 적은 부품이다. 식 F(e, w, ẋ; x, u, t) = 0을 회로망의 다른 식과 함께 푼다.

- `ports`: `["p: electrical", "n: electrical"]`처럼 이름과 종류. 식에서 포트의 위치량은 `p.v`로 쓴다.
  종류와 변수 이름은 `EQUATION_PORT_KINDS`에 있다. 신호 포트 (`signal_in`, `signal_out`)는 이름만 쓴다.
- `parameters`: 이름 => 수나 배열. 배열은 `lookup`과 `이름[1]`에서만 쓴다.
- `states`: 이름 => 시작값. 미분은 `der(이름)`이다.
- `variables`: 이름 => 풀이를 시작할 값. 대수 미지수다.
- `definitions`: 이름 => 식. 미지수를 늘리지 않는 중간 값이다.
- `flows`: 흐름량 이름 (`p.i`) => 포트에서 부품으로 들어가는 흐름량의 식. 적지 않은 포트의 흐름량은 0이다.
- `starts`: 포트 위치량 이름 (`p.v`, 신호 포트는 이름) => 풀이를 시작할 값. 적지 않으면 분야의 공칭값이다.
- `inputs`: 신호 입력의 이름. `outputs`: 이름 => 신호 출력의 식 (이름 차례로 번호를 붙인다).
- `modes`: 모드의 이름. 첫 모드에서 시작한다. 식에서 `mode`는 지금 모드의 번호 (1부터)다.
- `transitions`: `"locked -> sliding: f > 25 || f < -25"`처럼 전환과 조건. 조건이 참이 되는 시각을 찾아 멈춘다.
  `"free -> free: x < 0 && v < 0; velocity = -0.8 * v"`는 그 순간에 포트 1과 2의 상대 속도를 바꾼다. 속도는 양쪽
  관성에 충격량을 나누어 바꾼다. 이때 `mode`를 쓰는 식은 하나여야 한다.
- `separate_fluids`: `true`이면 포트마다 다른 유체를 이을 수 있다 (예: 연료 전지의 수소 쪽과 공기 쪽).
  `false`이면 같은 분야의 포트는 물성을 함께 쓴다.
- `equations`: `왼쪽 == 오른쪽` 꼴의 식. 수는 (변수) + (상태) + (`signal_out` 포트)의 수와 같아야 한다.
  상태만 있는 비선형 제약식 (`x^2 + y^2 == l^2`)은 시간으로 미분해서 푼다 (`differentiate_constraints`).

식에는 `+ - * / ^`, 비교, `&& || !`, `조건 ? a : b`, 시각 `t`, `pi`와 `TAPE_FUNCTIONS`의 함수,
`lookup(격자, …, 표, 값, …, "nearest")`를 쓸 수 있다. `delay(식, 지연 시간, 최대 지연, 시작 전의 값)`은 지난 값
v(t − τ)다. 최대 지연 [s]은 상수이고, 시작 전의 값을 적지 않으면 식의 첫 값을 쓴다. 조건이 바뀌는 시각을 따로 찾지 않으므로 값이 뛰는 조건은
시간 간격이 줄어든다.
"""
struct EquationComponent <: Component
    ports::Vector{EquationPort}
    initial_unknowns::Vector{Float64}
    initial_state_values::Vector{Float64}
    n_inputs::Int
    tape::EquationTape
    equation_steps::Vector{Int}
    flow_steps::Vector{Int}
    output_steps::Vector{Int}
    signal_ports::Vector{Int}
    columns::Vector{Int}
    linear::Bool
    port_starts::Vector{Union{Nothing, Float64}}
    separate_fluids::Bool
    modes::EquationModes
end

# 이름 => 값의 묶음을 이름 차례로 늘어놓는다.
named_entries(entries, label) = try
    sort!([String(name) => value for (name, value) in pairs(entries)]; by=first)
catch
    throw(ArgumentError("$label must be a table of names"))
end

function start_values(entries, label)
    return map(entries) do (name, value)
        if !isa(value, Real) || !isfinite(value)
            throw(ArgumentError("$label $name must have a finite start value"))
        end
        Float64(value)
    end
end

parameter_value(value::Real) = Float64(value)
function parameter_value(value::AbstractVector)
    # TOML의 겹친 배열은 행의 목록이다.
    if !isempty(value) && all(row -> row isa AbstractVector, value)
        if any(row -> length(row) != length(value[1]), value)
            throw(ArgumentError("parameter rows must have the same length"))
        end
        return Float64[value[i][j] for i in eachindex(value), j in eachindex(value[1])]
    end
    return Float64.(value)
end
parameter_value(value::AbstractArray) = Float64.(value)
parameter_value(value) = throw(ArgumentError("parameters must be numbers or arrays, got $(repr(value))"))

function EquationComponent(; ports, equations, parameters=Dict(), states=Dict(), variables=Dict(), definitions=Dict(),
        flows=Dict(), inputs=String[], outputs=Dict(), starts=Dict(), modes=String[], transitions=String[],
        separate_fluids=false)
    port_list = equation_ports(ports)
    state_entries = named_entries(states, "states")
    variable_entries = named_entries(variables, "variables")
    signal_ports = findall(port -> port.drives_signal, port_list)

    # 잎의 차례: 포트 위치량, 변수, 상태의 미분, 시각, 상태, 입력.
    leaves = Dict{String, Int}()
    state_rates = Dict{String, Int}()
    function add_leaf!(name)
        if haskey(leaves, name)
            throw(ArgumentError("name $name is used twice"))
        end
        leaves[name] = length(leaves) + length(state_rates) + 1
    end
    foreach(port -> add_leaf!(port.across_name), port_list)
    foreach(entry -> add_leaf!(first(entry)), variable_entries)
    for (name, _) in state_entries
        state_rates[name] = length(leaves) + length(state_rates) + 1
    end
    n_unknowns = length(leaves) + length(state_rates)
    add_leaf!("t")
    foreach(entry -> add_leaf!(first(entry)), state_entries)
    foreach(add_leaf!, String.(inputs))
    mode_names = String.(modes)
    if !allunique(mode_names) || isempty(mode_names) != isempty(transitions)
        throw(ArgumentError("modes need different names and at least one transition"))
    end
    isempty(mode_names) || add_leaf!("mode")
    values = Dict{String, Any}(name => parameter_value(value) for (name, value) in named_entries(parameters, "parameters"))
    formulas = Dict{String, Any}(name => read_expression(text) for (name, text) in named_entries(definitions, "definitions"))
    clash = intersect(keys(leaves), union(keys(values), keys(formulas)))
    if !isempty(clash)
        throw(ArgumentError("name $(first(clash)) is used twice"))
    end
    builder = TapeBuilder(leaves, values, formulas, state_rates, length(leaves) + length(state_rates))

    nodes = differentiate_constraints([read_expression(string(text)) for text in equations], Dict(state_entries), values, formulas)
    equation_steps = [equation_step!(builder, node, text) for (node, text) in zip(nodes, equations)]
    expected = length(variable_entries) + length(state_entries) + length(signal_ports)
    if length(equation_steps) != expected
        throw(ArgumentError("$expected equations are needed (variables, states and signal_out ports), got $(length(equation_steps))"))
    end
    flow_formulas = Dict(named_entries(flows, "flows"))
    flow_steps = map(port_list) do port
        text = isempty(port.flow_name) ? nothing : pop!(flow_formulas, port.flow_name, nothing)
        text === nothing ? 0 : expression_step!(builder, read_expression(string(text)))
    end
    if !isempty(flow_formulas)
        throw(ArgumentError("flow $(first(keys(flow_formulas))) is not a port flow; use $(join([port.flow_name for port in port_list], ", "))"))
    end
    mode_transitions = [equation_transition(text, mode_names) for text in transitions]
    guard_steps = [expression_step!(builder, transition.condition) for transition in mode_transitions]
    velocity_steps = [transition.velocity === nothing ? 0 : expression_step!(builder, transition.velocity)
        for transition in mode_transitions]
    switched = switched_equation(mode_transitions, nodes, flow_steps)
    output_steps = [expression_step!(builder, read_expression(string(text))) for (_, text) in named_entries(outputs, "outputs")]
    tape, number = finish_tape(builder, n_unknowns + 1)
    equation_numbers = number.(equation_steps)
    flow_numbers = [step == 0 ? 0 : number(step) for step in flow_steps]
    levels = tape_levels(tape, n_unknowns)
    line(step) = step == 0 ? 0 : number(step)
    mode_table = EquationModes(mode_names, mode_transitions, line.(guard_steps), line.(velocity_steps), get(leaves, "mode", 0), switched)
    linear = all(step -> step == 0 || levels[step] <= 2, [equation_numbers; flow_numbers])
    start_entries = named_entries(starts, "starts")
    start_table = Dict(first.(start_entries) .=> start_values(start_entries, "start"))
    port_starts = Union{Nothing, Float64}[pop!(start_table, port.across_name, nothing) for port in port_list]
    if !isempty(start_table)
        throw(ArgumentError("start $(first(keys(start_table))) is not a port value"))
    end
    unknowns = [start_values(variable_entries, "variable"); zeros(length(state_entries) + length(signal_ports))]
    return EquationComponent(port_list, unknowns, start_values(state_entries, "state"), length(inputs), tape,
        equation_numbers, flow_numbers, number.(output_steps), signal_ports, zeros(Int, n_unknowns), linear, port_starts,
        separate_fluids, mode_table)
end

# `왼쪽 == 오른쪽`을 왼쪽 − 오른쪽으로 바꾼다.
function equation_step!(builder, node, text)
    if !isa(node, Expr) || node.head !== :call || node.args[1] !== :(==) || length(node.args) != 3
        throw(ArgumentError("equation $(repr(text)) must look like \"left == right\""))
    end
    return add_step!(builder, :-, expression_step!(builder, node.args[2]), expression_step!(builder, node.args[3]))
end

port_domains(component::EquationComponent) = Tuple(port.domain for port in component.ports)
port_node_suffixes(component::EquationComponent) = Tuple(port.suffix for port in component.ports)
component_states(component::EquationComponent) = length(component.initial_state_values)
component_internals(component::EquationComponent) = length(component.initial_unknowns)
component_inputs(component::EquationComponent) = component.n_inputs
has_delays(component::EquationComponent) = !isempty(component.tape.delays.operands)
component_outputs(component::EquationComponent) = length(component.output_steps)
initial_states(component::EquationComponent) = component.initial_state_values
initial_internals(component::EquationComponent) = component.initial_unknowns
is_linear(component::EquationComponent) = component.linear
initial_across(component::EquationComponent) = component.port_starts
port_parameter_group(component::EquationComponent, port) = component.separate_fluids ? component.ports[port].group : 1

# 잎에 지금 점의 값을 넣고, 편미분 열이 가리키는 전체 미지수 번호를 적는다.
function load_point!(component::EquationComponent, view, point, mode)
    values = component.tape.values
    columns = component.columns
    n_ports = length(component.ports)
    for port in 1:n_ports
        values[port] = across(point, view, port)
        columns[port] = port_node(view, port)
    end
    for k in 1:length(columns)-n_ports
        values[n_ports + k] = internal(point, view, k)
        columns[n_ports + k] = view.internals[k]
    end
    offset = length(columns) + 1
    values[offset] = point.t
    for k in eachindex(component.initial_state_values)
        values[offset + k] = state(point, view, k)
    end
    offset += length(component.initial_state_values)
    for k in 1:component.n_inputs
        values[offset + k] = input(point, view, k)
    end
    if component.modes.mode_leaf != 0
        values[component.modes.mode_leaf] = mode
    end
    return nothing
end

function add_step_row!(residual, jacobian, component, row, step)
    if row == 0 || step == 0
        return nothing
    end
    tape = component.tape
    residual[row] += tape.values[step]
    if tape.moving[step]
        for (k, column) in enumerate(component.columns)
            slope = tape.gradients[k, step]
            if slope != 0
                add_jacobian!(jacobian, row, column, slope)
            end
        end
    end
    return nothing
end

function evaluate!(residual, jacobian, component::EquationComponent, view, point, mode)
    load_point!(component, view, point, mode)
    run_tape!(component.tape; with_gradients=true)
    for (port, step) in enumerate(component.flow_steps)
        add_step_row!(residual, jacobian, component, port_node(view, port), step)
    end
    for (k, step) in enumerate(component.equation_steps)
        row = view.internals[k]
        if mode < 0 && k == component.modes.switched_equation
            # 충격량을 구하는 모드: 포트 1로 들어가는 흐름 = 0 또는 1.
            add_step_row!(residual, jacobian, component, row, component.flow_steps[1])
            residual[row] -= mode == EQUATION_PROBE_MODE ? 1.0 : 0.0
            continue
        end
        add_step_row!(residual, jacobian, component, row, step)
    end
    # 신호를 내보내는 포트의 절점 식: 이 부품이 채우는 흐름량 = 0.
    first_drive = length(component.initial_unknowns) - length(component.signal_ports)
    for (k, port) in enumerate(component.signal_ports)
        add_flow!(residual, view, port, internal(point, view, first_drive + k))
        add_jacobian!(jacobian, port_node(view, port), view.internals[first_drive + k], 1.0)
    end
    return nothing
end

# 시각에 대한 편미분은 편미분 목록의 마지막 자리에 있다.
function time_derivative!(residual_rate, component::EquationComponent, view, point, mode)
    load_point!(component, view, point, mode)
    run_tape!(component.tape; with_gradients=true)
    time_row = length(component.columns) + 1
    slope(step) = step != 0 && component.tape.moving[step] ? component.tape.gradients[time_row, step] : 0.0
    for (port, step) in enumerate(component.flow_steps)
        add_flow!(residual_rate, view, port, slope(step))
    end
    for (k, step) in enumerate(component.equation_steps)
        hidden = mode < 0 && k == component.modes.switched_equation
        add_equation!(residual_rate, view, k, slope(hidden ? component.flow_steps[1] : step))
    end
    return nothing
end

function state_derivatives!(dx, component::EquationComponent, view, point, mode)
    first_rate = length(component.initial_unknowns) - length(component.signal_ports) - length(component.initial_state_values)
    for k in eachindex(component.initial_state_values)
        dx[view.states[k]] = internal(point, view, first_rate + k)
    end
    return nothing
end

function component_outputs!(y, component::EquationComponent, view, point, mode)
    load_point!(component, view, point, mode)
    run_tape!(component.tape; with_gradients=false)
    for (k, step) in enumerate(component.output_steps)
        y[view.outputs[k]] = component.tape.values[step]
    end
    return nothing
end

function record_component_history!(component::EquationComponent, view, point, mode, new_segment)
    if has_delays(component)
        load_point!(component, view, point, mode)
        run_tape!(component.tape; with_gradients=false)
        record_delays!(component.tape, new_segment)
    end
    return nothing
end

forget_component_history!(component::EquationComponent) = (empty!(component.tape.delays.history.segments); nothing)

component_guards(component::EquationComponent) = length(component.modes.transitions)
guard_directions(component::EquationComponent) = ntuple(_ -> 1, component_guards(component))
initial_mode(component::EquationComponent) = isempty(component.modes.names) ? 0 : 1
reset_free_mode(::EquationComponent) = EQUATION_FREE_MODE
reset_probe_mode(::EquationComponent) = EQUATION_PROBE_MODE
yields_to_impulse(component::EquationComponent) = !isempty(component.modes.transitions)
resets_while_settling(component::EquationComponent) = component.modes.switched_equation != 0

function guards!(g, component::EquationComponent, view, point, mode)
    modes = component.modes
    if isempty(modes.transitions)
        return nothing
    end
    load_point!(component, view, point, mode)
    run_tape!(component.tape; with_gradients=false)
    for (k, transition) in enumerate(modes.transitions)
        g[view.guards[k]] = transition.from == mode ? component.tape.values[modes.guard_steps[k]] : -1.0
    end
    return nothing
end

function next_mode(component::EquationComponent, mode, guard)
    transition = component.modes.transitions[guard]
    return transition.from == mode ? transition.to : mode
end

function velocity_reset(component::EquationComponent, mode, guard, view, point)
    modes = component.modes
    step = modes.velocity_steps[guard]
    if step == 0 || modes.transitions[guard].from != mode
        return nothing
    end
    load_point!(component, view, point, mode)
    run_tape!(component.tape; with_gradients=false)
    return modes.transitions[guard].to, component.tape.values[step], nothing
end
