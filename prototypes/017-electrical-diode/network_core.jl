# 시제품 017: 분야와 상관없는 물리 회로망 핵심 (흐름량·위치량 회로망).
#
# 목적: 부품 하나를 "포트 + 식" 정의 하나로 더한다. 조립 코드는 부품 종류를 모른다.
# Simscape 1D 블록 전체(docs/simscape-coverage.md)에 닿으려면 이 구조가 먼저 필요하다.
#
# 분야마다 위치량(across)과 흐름량(through)이 있다.
#   전기:      위치량 전위 [V],        흐름량 전류 [A]
#   열:        위치량 온도 [K],        흐름량 열흐름 [W]
#   기계 직선: 위치량 속도 [m/s],      흐름량 힘 [N]
#   기계 회전: 위치량 각속도 [rad/s],  흐름량 토크 [N·m]
#
# 미지수와 식
#   상태 x:   부품이 가진 미분 변수 (커패시터 전압, 인덕터 전류, 질량 속도, ...). 부품 순서로 쌓는다.
#   입력 u:   회로망 밖에서 들어오는 신호 (제어 전압원의 전압 등). 부품 순서로 쌓는다.
#   대수 미지수 z = [절점 위치량 (기준 절점 제외); 부품 내부 미지수]
#   식 F(z; x, u, t) = 0:
#     절점 행:  그 절점에서 나가는 흐름량의 합 = 0   (전기의 KCL과 같다)
#     부품 행:  부품 내부 미지수 하나마다 식 하나
#   Newton 법으로 F = 0을 푼다. 선형 회로망은 한 번에 풀린다.
#   그다음 부품이 dx/dt와 출력 y(센서 값)를 계산한다.
#
# 부품이 정의하는 함수 (기본값이 있으면 괄호 안). p는 NetworkPoint(z, x, u, t)다.
#   port_domains(c)                    포트마다 분야 타입의 튜플
#   n_states(c) (0), n_internals(c) (0), n_inputs(c) (0), n_outputs(c) (0), n_guards(c) (0), is_linear(c) (true)
#   initial_states(c)                  상태의 처음 값
#   evaluate!(F, J, c, view, p, mode)  잔차와 야코비안에 자기 몫을 더한다
#   state_derivatives!(dx, c, view, p, mode), outputs!(y, c, view, p, mode)
#   guards!(g, c, view, p, mode), guard_directions(c), next_mode(c, mode, guard), initial_mode(c) (0)
#   settled_mode(c, view, p, mode)     지금 값과 맞는 모드 (t = 0과 사건 직후에 쓴다)
#   newton_step_scale(c, view, p, step) Newton 걸음을 줄일 비율 (지수 다이오드의 전압 제한)

using LinearAlgebra
const NEWTON_FAILURES = Ref(0)   # 우변에서 Newton이 실패해 NaN을 돌려준 횟수 (문제 기록 1.23)
using NuriODE: ODEProblem, StateEvents, EventProblem

# ------------------------------------------------------------ 분야
abstract type Domain end
struct Electrical <: Domain end
struct Thermal <: Domain end
struct Translational <: Domain end
struct Rotational <: Domain end

abstract type Component end

# 한 시점의 값 묶음
struct NetworkPoint{Z, X, U}
    z::Z
    x::X
    u::U
    t::Float64
end

# 기본값
n_states(c::Component) = 0
n_internals(c::Component) = 0
n_inputs(c::Component) = 0
n_outputs(c::Component) = 0
n_guards(c::Component) = 0
is_linear(c::Component) = true
initial_mode(c::Component) = 0
initial_states(c::Component) = Float64[]
state_derivatives!(dx, c::Component, view, p, mode) = nothing
outputs!(y, c::Component, view, p, mode) = nothing
guards!(g, c::Component, view, p, mode) = nothing
guard_directions(c::Component) = Int[]
next_mode(c::Component, mode, guard) = mode
settled_mode(c::Component, view, p, mode) = mode
newton_step_scale(c::Component, view, p, step) = 1.0

# ------------------------------------------------------------ 부품이 보는 자기 자리
# 부품은 전체 벡터의 어느 칸이 자기 것인지 이 구조로만 안다.
struct LocalView
    nodes::Vector{Int}          # 포트마다 절점 번호. 0은 기준 절점
    internals::UnitRange{Int}   # 내부 미지수의 z 번호 (같은 번호가 그 부품 식의 행 번호)
    states::UnitRange{Int}      # 상태의 x 번호
    inputs::UnitRange{Int}      # 입력의 u 번호
    outputs::UnitRange{Int}     # 출력의 y 번호
    guards::UnitRange{Int}      # 감시 함수 번호
end

# 포트 번호를 절점 번호로 바꾼다. 포트가 하나인 부품(질량, 열용량)의 "포트 2"는 기준 절점(0)이다.
# 그래서 두 포트용 공통 함수를 포트 하나인 부품도 그대로 쓴다.
function port_node(view::LocalView, port)
    if port > length(view.nodes)
        return 0
    end
    return view.nodes[port]
end

# 포트의 위치량. 기준 절점은 0이다. v는 z 또는 Newton 걸음 벡터다.
function node_value(v, view::LocalView, port)
    node = port_node(view, port)
    if node == 0
        return 0.0
    end
    return v[node]
end

across(p::NetworkPoint, view::LocalView, port) = node_value(p.z, view, port)
internal(p::NetworkPoint, view::LocalView, k) = p.z[view.internals[k]]
state(p::NetworkPoint, view::LocalView, k) = p.x[view.states[k]]
input(p::NetworkPoint, view::LocalView, k) = p.u[view.inputs[k]]

# 포트를 통해 절점에서 부품 안으로 흘러 나가는 흐름량 value를 그 절점 행에 더한다.
function add_flow!(F, view::LocalView, port, value)
    node = port_node(view, port)
    if node != 0
        F[node] += value
    end
    return nothing
end

# 부품 식 k의 잔차를 더한다.
function add_equation!(F, view::LocalView, k, value)
    F[view.internals[k]] += value
    return nothing
end

# 야코비안의 행과 열. 0은 기준 절점이라 건너뛴다.
flow_row(view::LocalView, port) = port_node(view, port)
equation_row(view::LocalView, k) = view.internals[k]
across_column(view::LocalView, port) = port_node(view, port)
internal_column(view::LocalView, k) = view.internals[k]

function add_jacobian!(J, row, column, value)
    if row != 0 && column != 0
        J[row, column] += value
    end
    return nothing
end

# 두 포트 a, b 사이의 흐름량이 G (e_a − e_b)일 때 야코비안 몫. 저항, 댐퍼, 열저항이 함께 쓴다.
function stamp_conductance!(J, view::LocalView, a, b, conductance)
    add_jacobian!(J, flow_row(view, a), across_column(view, a), conductance)
    add_jacobian!(J, flow_row(view, a), across_column(view, b), -conductance)
    add_jacobian!(J, flow_row(view, b), across_column(view, a), -conductance)
    add_jacobian!(J, flow_row(view, b), across_column(view, b), conductance)
    return nothing
end

# 내부 미지수 k가 포트 a에서 b로 가는 흐름량일 때 야코비안 몫 (절점 행).
function stamp_internal_flow!(J, view::LocalView, a, b, k, factor)
    add_jacobian!(J, flow_row(view, a), internal_column(view, k), factor)
    add_jacobian!(J, flow_row(view, b), internal_column(view, k), -factor)
    return nothing
end

# 부품 식 k가 (e_a − e_b) − ... = 0 꼴일 때 위치량 열의 야코비안 몫.
function stamp_across_difference!(J, view::LocalView, k, a, b)
    add_jacobian!(J, equation_row(view, k), across_column(view, a), 1.0)
    add_jacobian!(J, equation_row(view, k), across_column(view, b), -1.0)
    return nothing
end

# ------------------------------------------------------------ 회로망 조립
mutable struct Network
    node_domains::Vector{DataType}
    node_names::Vector{String}
    components::Vector{Component}
    component_names::Vector{String}
    views::Vector{LocalView}
    n_internals::Int
    n_states::Int
    n_inputs::Int
    n_outputs::Int
    n_guards::Int
end

Network() = Network(DataType[], String[], Component[], String[], LocalView[], 0, 0, 0, 0, 0)

"""
    add_node!(network, domain, name) -> 절점 번호

분야 `domain`의 절점을 만든다. 기준 절점은 번호 0이며 만들지 않는다.
"""
function add_node!(network::Network, domain::Type{<:Domain}, name::String)
    push!(network.node_domains, domain)
    push!(network.node_names, name)
    return length(network.node_domains)
end

"""
    add_component!(network, name, component, nodes...) -> 부품 번호

부품을 절점에 잇는다. 포트의 분야와 절점의 분야가 다르면 오류다. 0은 기준 절점이다.
"""
function add_component!(network::Network, name::String, component::Component, nodes::Int...)
    domains = port_domains(component)
    if length(nodes) != length(domains)
        throw(ArgumentError("$name ($(typeof(component))) needs $(length(domains)) nodes, got $(length(nodes))"))
    end
    for (port, node) in enumerate(nodes)
        if node != 0 && network.node_domains[node] != domains[port]
            throw(ArgumentError("$name port $port is $(domains[port]), node $(network.node_names[node]) is $(network.node_domains[node])"))
        end
    end
    push!(network.components, component)
    push!(network.component_names, name)
    push!(network.views, LocalView(collect(nodes), 1:0, 1:0, 1:0, 1:0, 1:0))
    return length(network.components)
end

# 모든 부품을 더한 뒤 내부 미지수, 상태, 입력, 출력, 감시 함수의 번호를 정한다.
function finalize!(network::Network)
    n_nodes = length(network.node_domains)
    internal_next = n_nodes
    state_next = 0
    input_next = 0
    output_next = 0
    guard_next = 0
    for (index, c) in enumerate(network.components)
        internals = (internal_next + 1):(internal_next + n_internals(c))
        states = (state_next + 1):(state_next + n_states(c))
        inputs = (input_next + 1):(input_next + n_inputs(c))
        outputs = (output_next + 1):(output_next + n_outputs(c))
        guards = (guard_next + 1):(guard_next + n_guards(c))
        network.views[index] = LocalView(network.views[index].nodes, internals, states, inputs, outputs, guards)
        internal_next += n_internals(c)
        state_next += n_states(c)
        input_next += n_inputs(c)
        output_next += n_outputs(c)
        guard_next += n_guards(c)
    end
    # 아무 부품에도 닿지 않은 절점은 식이 비어 야코비안이 특이해진다. 원인을 바로 알려 준다.
    connected = falses(n_nodes)
    for view in network.views
        for node in view.nodes
            if node != 0
                connected[node] = true
            end
        end
    end
    for node in 1:n_nodes
        if !connected[node]
            throw(ArgumentError("node $(network.node_names[node]) is not connected to any component"))
        end
    end
    network.n_internals = internal_next - n_nodes
    network.n_states = state_next
    network.n_inputs = input_next
    network.n_outputs = output_next
    network.n_guards = guard_next
    return network
end

n_unknowns(network::Network) = length(network.node_domains) + network.n_internals

function initial_state_vector(network::Network)
    x = zeros(network.n_states)
    for (c, view) in zip(network.components, network.views)
        if n_states(c) > 0
            x[view.states] .= initial_states(c)
        end
    end
    return x
end

# ------------------------------------------------------------ 대수 미지수 풀기
struct Workspace
    F::Vector{Float64}
    J::Matrix{Float64}
    z::Vector{Float64}
    step::Vector{Float64}
    modes::Vector{Int}
    linear::Bool
end

function Workspace(network::Network)
    n = n_unknowns(network)
    modes = [initial_mode(c) for c in network.components]
    linear = all(is_linear, network.components)
    return Workspace(zeros(n), zeros(n, n), zeros(n), zeros(n), modes, linear)
end

function assemble!(work::Workspace, network::Network, p::NetworkPoint)
    fill!(work.F, 0.0)
    fill!(work.J, 0.0)
    for (index, c) in enumerate(network.components)
        evaluate!(work.F, work.J, c, network.views[index], p, work.modes[index])
    end
    return nothing
end

# 야코비안이 특이하면 원인을 알려 준다. 흔한 원인은 종속 상태다:
# 위치량 저장형/원천의 고리 (병렬 커패시터, 커패시터와 전압원, 같은 절점의 두 질량),
# 흐름량 저장형의 자름 집합 (중간 절점에 다른 것이 없는 직렬 인덕터).
# 판정은 LU 분해의 정확한 0 피벗과 유한하지 않은 값만 본다. 피벗 크기의 비로 판정하면
# 켜진 지수 다이오드처럼 컨덕턴스가 큰 부품이 있을 때 틀리게 특이로 본다 (문제 기록 1.21).
function factorize_or_explain(work::Workspace, network::Network, t)
    if all(isfinite, work.J)
        factorization = lu(work.J; check=false)
        if issuccess(factorization)
            return factorization
        end
    end
    modes = join(("$(network.component_names[k])=$(work.modes[k])" for k in eachindex(work.modes) if n_guards(network.components[k]) > 0), ", ")
    finite = all(isfinite, work.J) ? "" : " Jacobian has non-finite entries."
    throw(ErrorException("singular network equations at t = $t.$finite Likely dependent states " *
        "(loop of capacitors/voltage sources/ideal diodes that are on, or a node joined only by inductors/current sources). " *
        "Modes: [$modes]"))
end

# Newton 법: J Δz = −F(z). 비선형 부품이 걸음을 줄일 수 있다 (지수 다이오드의 전압 제한).
function solve_algebraic!(work::Workspace, network::Network, x, u, t)
    p = NetworkPoint(work.z, x, u, t)
    for iteration in 1:200
        assemble!(work, network, p)
        factorization = factorize_or_explain(work, network, t)
        ldiv!(work.step, factorization, work.F)
        if work.linear
            work.z .-= work.step
            return work.z
        end
        scale = 1.0
        for (index, c) in enumerate(network.components)
            scale = min(scale, newton_step_scale(c, network.views[index], p, work.step))
        end
        work.z .-= scale .* work.step
        if scale == 1.0 && maximum(abs, work.step; init=0.0) <= 1e-12 * max(1.0, maximum(abs, work.z; init=0.0))
            return work.z
        end
    end
    throw(ErrorException("network Newton iteration did not converge at t = $t"))
end

# 지금 값과 맞지 않는 모드를 고친다. 고친 뒤 다시 풀고, 더 바뀌지 않을 때까지 되풀이한다.
# t = 0 (예: 처음부터 순방향인 다이오드)과 사건 직후 (여러 감시 함수가 같은 순간에 0을 지남)에 쓴다.
#   위로 지나는 감시 함수(방향 +1): 값이 양수이면 모드가 맞지 않으므로 next_mode로 바꾼다.
#     값이 정확히 0이면 (예: t = 0에서 모든 값이 0) 짧은 시간 δ 뒤의 값 g(x + δ dx/dt, t + δ)의 부호로 정한다.
#     C21은 t = 0에서 u_D = 0이고 내려가므로 꺼짐을 유지한다. 순방향 이상 다이오드와 커패시터가
#     병렬이면 올라가므로 켜짐으로 바뀐다 (그 뒤 종속 상태라 특이 오류가 난다).
#   양쪽 방향 감시 함수(방향 0, 꺾이는 점): 부품의 settled_mode가 정한다.
# 사건으로 방금 바뀐 부품(frozen)은 고치지 않는다. 그 감시 함수는 전환 직후 0 근처라 반올림 오차로
# 부호가 틀릴 수 있어서, 고치면 모드가 앞뒤로 흔들린다.
function settle_modes!(work::Workspace, network::Network, x, u, t; frozen=Int[], probe_inputs=nothing, probe_time_s=0.0)
    g = zeros(network.n_guards)
    g_probe = zeros(network.n_guards)
    dx = zeros(network.n_states)
    for round in 1:(2 * length(network.components) + 2)
        solve_algebraic!(work, network, x, u, t)
        p = NetworkPoint(work.z, x, u, t)
        for (index, c) in enumerate(network.components)
            guards!(g, c, network.views[index], p, work.modes[index])
        end
        probed = false
        changed = false
        for (index, c) in enumerate(network.components)
            if index in frozen || n_guards(c) == 0
                continue
            end
            view = network.views[index]
            directions = guard_directions(c)
            for (local_guard, guard) in enumerate(view.guards)
                if directions[local_guard] == 0
                    new_mode = settled_mode(c, view, p, work.modes[index])
                    switch = new_mode != work.modes[index]
                elseif g[guard] > 0
                    switch = true
                elseif g[guard] == 0 && probe_inputs !== nothing
                    if !probed
                        # 짧은 시간 뒤의 감시 함수 값. 모드는 지금 그대로 두고 계산한다.
                        network_derivatives!(dx, work, network, x, u, t)
                        x_probe = x .+ probe_time_s .* dx
                        u_probe = probe_inputs(t + probe_time_s)
                        solve_algebraic!(work, network, x_probe, u_probe, t + probe_time_s)
                        p_probe = NetworkPoint(work.z, x_probe, u_probe, t + probe_time_s)
                        for (k, other) in enumerate(network.components)
                            guards!(g_probe, other, network.views[k], p_probe, work.modes[k])
                        end
                        solve_algebraic!(work, network, x, u, t)
                        probed = true
                    end
                    switch = g_probe[guard] > 0
                else
                    switch = false
                end
                if switch
                    work.modes[index] = next_mode(c, work.modes[index], local_guard)
                    changed = true
                    break
                end
            end
        end
        if !changed
            return work.modes
        end
    end
    throw(ErrorException("network modes did not settle at t = $t"))
end

function network_derivatives!(dx, work::Workspace, network::Network, x, u, t)
    p = NetworkPoint(work.z, x, u, t)
    for (index, c) in enumerate(network.components)
        state_derivatives!(dx, c, network.views[index], p, work.modes[index])
    end
    return dx
end

function network_outputs!(y, work::Workspace, network::Network, x, u, t)
    p = NetworkPoint(work.z, x, u, t)
    for (index, c) in enumerate(network.components)
        outputs!(y, c, network.views[index], p, work.modes[index])
    end
    return y
end

# ------------------------------------------------------------ 사건 문제로 바꾸기
"""
    network_event_problem(network, t_span; inputs = t -> Float64[]) -> (EventProblem, Workspace)

015의 사건 적분기가 푸는 문제로 바꾼다. `inputs(t)`는 입력 벡터 u를 준다 (NuriSystem에서는 다른 블록의 출력).
감시 함수가 0을 지나면 그 부품의 모드를 바꾸고, 다른 부품의 모드도 맞춘다.
"""
function network_event_problem(network::Network, t_span; inputs=t -> Float64[])
    work = Workspace(network)
    z_saved = zeros(length(work.z))
    function rhs!(dx, x, t)
        u = inputs(t)
        copyto!(z_saved, work.z)
        try
            solve_algebraic!(work, network, x, u, t)
        catch err
            if err isa ErrorException && startswith(err.msg, "network Newton iteration did not converge")
                # 시험 걸음의 중간 상태가 크게 벗어나 Newton이 실패했다. 우변을 NaN으로 돌려주면
                # 적분기가 이 시험 걸음을 거부하고 간격을 줄인다 (문제 기록 1.23). 다음 풀이는 앞의 좋은 값에서 시작한다.
                NEWTON_FAILURES[] += 1
                copyto!(work.z, z_saved)
                fill!(dx, NaN)
                return nothing
            end
            rethrow()
        end
        network_derivatives!(dx, work, network, x, u, t)
        return nothing
    end
    function all_guards!(g, x, t)
        u = inputs(t)
        solve_algebraic!(work, network, x, u, t)
        p = NetworkPoint(work.z, x, u, t)
        for (index, c) in enumerate(network.components)
            guards!(g, c, network.views[index], p, work.modes[index])
        end
        return nothing
    end
    owner = zeros(Int, network.n_guards)
    for (index, view) in enumerate(network.views)
        owner[view.guards] .= index
    end
    function affect!(x, t, triggered)
        switched = Int[]
        for guard in triggered
            index = owner[guard]
            local_guard = guard - first(network.views[index].guards) + 1
            work.modes[index] = next_mode(network.components[index], work.modes[index], local_guard)
            push!(switched, index)
        end
        settle_modes!(work, network, x, inputs(t), t; frozen=switched)
        return nothing
    end
    directions = Int[]
    for c in network.components
        append!(directions, guard_directions(c))
    end
    x0 = initial_state_vector(network)
    probe_time_s = 1e-9 * (last(t_span) - first(t_span))
    settle_modes!(work, network, x0, inputs(first(t_span)), first(t_span); probe_inputs=inputs, probe_time_s)
    problem = ODEProblem(rhs!, x0, t_span)
    if isempty(directions)
        # 감시 함수가 없으면 늘 양수인 가짜 감시 함수 하나를 둔다.
        return EventProblem(problem, StateEvents((g, x, t) -> (g[1] = 1.0; nothing), [1]; terminal=[false])), work
    end
    return EventProblem(problem, StateEvents(all_guards!, directions; affect!)), work
end
