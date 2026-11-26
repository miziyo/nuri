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
#   대수 미지수 z = [절점 위치량 (기준 절점 제외); 부품 내부 미지수]
#   식 F(z; x, t) = 0:
#     절점 행:  그 절점에서 나가는 흐름량의 합 = 0   (전기의 KCL과 같다)
#     부품 행:  부품 내부 미지수 하나마다 식 하나
#   상태와 시각이 주어지면 Newton 법으로 F = 0을 푼다. 선형 회로망은 한 번에 풀린다.
#   그다음 부품이 dx/dt를 z, x, t로 계산한다.
#
# 부품이 정의하는 함수 (기본값이 있으면 괄호 안)
#   port_domains(c)            포트마다 분야 타입의 튜플
#   n_states(c) (0), n_internals(c) (0), n_guards(c) (0), is_linear(c) (true)
#   initial_states(c)          상태의 처음 값 (n_states가 0이면 필요 없음)
#   evaluate!(F, J, c, view, z, x, t, mode)    잔차와 야코비안에 자기 몫을 더한다
#   state_derivatives!(dx, c, view, z, x, t, mode)
#   guards!(g, c, view, z, x, t, mode), guard_directions(c), next_mode(c, mode, guard), initial_mode(c) (0)
#
# 사용: include 해서 쓴다. 확인 스크립트는 network_core_check.jl

using LinearAlgebra
using NuriODE: ODEProblem, StateEvents, EventProblem

# ------------------------------------------------------------ 분야
abstract type Domain end
struct Electrical <: Domain end
struct Thermal <: Domain end
struct Translational <: Domain end
struct Rotational <: Domain end

abstract type Component end

# 기본값
n_states(c::Component) = 0
n_internals(c::Component) = 0
n_guards(c::Component) = 0
is_linear(c::Component) = true
initial_mode(c::Component) = 0
initial_states(c::Component) = Float64[]
state_derivatives!(dx, c::Component, view, z, x, t, mode) = nothing
guards!(g, c::Component, view, z, x, t, mode) = nothing
guard_directions(c::Component) = Int[]
next_mode(c::Component, mode, guard) = mode

# ------------------------------------------------------------ 부품이 보는 자기 자리
# 부품은 전체 벡터의 어느 칸이 자기 것인지 이 구조로만 안다.
struct LocalView
    nodes::Vector{Int}          # 포트마다 절점 번호. 0은 기준 절점
    internals::UnitRange{Int}   # 내부 미지수의 z 번호 (같은 번호가 그 부품 식의 행 번호)
    states::UnitRange{Int}      # 상태의 x 번호
    guards::UnitRange{Int}      # 감시 함수 번호
end

# 포트 p의 위치량. 기준 절점은 0이다.
function across(z, view::LocalView, port)
    node = view.nodes[port]
    if node == 0
        return 0.0
    end
    return z[node]
end

internal(z, view::LocalView, k) = z[view.internals[k]]
state(x, view::LocalView, k) = x[view.states[k]]

# 포트 p를 통해 절점에서 부품 안으로 흘러 나가는 흐름량 value를 그 절점 행에 더한다.
function add_flow!(F, view::LocalView, port, value)
    node = view.nodes[port]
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
flow_row(view::LocalView, port) = view.nodes[port]
equation_row(view::LocalView, k) = view.internals[k]
across_column(view::LocalView, port) = view.nodes[port]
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
    views::Vector{LocalView}
    n_internals::Int
    n_states::Int
    n_guards::Int
end

Network() = Network(DataType[], String[], Component[], LocalView[], 0, 0, 0)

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
    add_component!(network, component, nodes...) -> 부품 번호

부품을 절점에 잇는다. 포트의 분야와 절점의 분야가 다르면 오류다. 0은 기준 절점이다.
"""
function add_component!(network::Network, component::Component, nodes::Int...)
    domains = port_domains(component)
    if length(nodes) != length(domains)
        throw(ArgumentError("$(typeof(component)) needs $(length(domains)) nodes, got $(length(nodes))"))
    end
    for (port, node) in enumerate(nodes)
        if node != 0 && network.node_domains[node] != domains[port]
            throw(ArgumentError("$(typeof(component)) port $port is $(domains[port]), node $(network.node_names[node]) is $(network.node_domains[node])"))
        end
    end
    push!(network.components, component)
    push!(network.views, LocalView(collect(nodes), 1:0, 1:0, 1:0))
    return length(network.components)
end

# 모든 부품을 더한 뒤 내부 미지수, 상태, 감시 함수의 번호를 정한다.
function finalize!(network::Network)
    n_nodes = length(network.node_domains)
    internal_next = n_nodes
    state_next = 0
    guard_next = 0
    for (index, c) in enumerate(network.components)
        internals = (internal_next + 1):(internal_next + n_internals(c))
        states = (state_next + 1):(state_next + n_states(c))
        guards = (guard_next + 1):(guard_next + n_guards(c))
        network.views[index] = LocalView(network.views[index].nodes, internals, states, guards)
        internal_next += n_internals(c)
        state_next += n_states(c)
        guard_next += n_guards(c)
    end
    network.n_internals = internal_next - n_nodes
    network.n_states = state_next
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
    modes::Vector{Int}
    linear::Bool
end

function Workspace(network::Network)
    n = n_unknowns(network)
    modes = [initial_mode(c) for c in network.components]
    linear = all(is_linear, network.components)
    return Workspace(zeros(n), zeros(n, n), zeros(n), modes, linear)
end

function assemble!(work::Workspace, network::Network, x, t)
    fill!(work.F, 0.0)
    fill!(work.J, 0.0)
    for (index, c) in enumerate(network.components)
        evaluate!(work.F, work.J, c, network.views[index], work.z, x, t, work.modes[index])
    end
    return nothing
end

# Newton 법: J Δz = −F(z). 선형 회로망은 한 번의 풀이로 끝난다.
function solve_algebraic!(work::Workspace, network::Network, x, t)
    for iteration in 1:50
        assemble!(work, network, x, t)
        step = work.J \ work.F
        work.z .-= step
        if work.linear
            return work.z
        end
        if maximum(abs, step; init=0.0) <= 1e-14 * max(1.0, maximum(abs, work.z; init=0.0))
            return work.z
        end
    end
    throw(ErrorException("network Newton iteration did not converge at t = $t"))
end

function network_derivatives!(dx, work::Workspace, network::Network, x, t)
    for (index, c) in enumerate(network.components)
        state_derivatives!(dx, c, network.views[index], work.z, x, t, work.modes[index])
    end
    return dx
end

# ------------------------------------------------------------ 사건 문제로 바꾸기
"""
    network_event_problem(network, t_span) -> (EventProblem, Workspace)

015의 사건 적분기가 푸는 문제로 바꾼다. 감시 함수가 0을 지나면 그 부품의 모드를 바꾼다.
"""
function network_event_problem(network::Network, t_span)
    work = Workspace(network)
    function rhs!(dx, x, t)
        solve_algebraic!(work, network, x, t)
        network_derivatives!(dx, work, network, x, t)
        return nothing
    end
    function all_guards!(g, x, t)
        solve_algebraic!(work, network, x, t)
        for (index, c) in enumerate(network.components)
            guards!(g, c, network.views[index], work.z, x, t, work.modes[index])
        end
        return nothing
    end
    owner = zeros(Int, network.n_guards)
    for (index, view) in enumerate(network.views)
        owner[view.guards] .= index
    end
    function affect!(x, t, triggered)
        for guard in triggered
            index = owner[guard]
            local_guard = guard - first(network.views[index].guards) + 1
            work.modes[index] = next_mode(network.components[index], work.modes[index], local_guard)
        end
        return nothing
    end
    directions = Int[]
    for c in network.components
        append!(directions, guard_directions(c))
    end
    problem = ODEProblem(rhs!, initial_state_vector(network), t_span)
    if isempty(directions)
        # 감시 함수가 없으면 늘 양수인 가짜 감시 함수 하나를 둔다.
        return EventProblem(problem, StateEvents((g, x, t) -> (g[1] = 1.0; nothing), [1]; terminal=[false])), work
    end
    return EventProblem(problem, StateEvents(all_guards!, directions; affect!)), work
end
