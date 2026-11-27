# 부품 방정식이 참조하는 전역 위치와 조립 도우미를 정의한다.

"""
    LocalView(nodes, internals, states, inputs, outputs, guards)

포트 위치량 e와 내부 미지수 z, 상태 x, 입력 u, 출력 y, 감시 함수 g의 인덱스를 보관한다.
절점 번호 0은 e = 0인 기준 절점이다.
"""
struct LocalView
    nodes::Vector{Int}
    internals::UnitRange{Int}
    states::UnitRange{Int}
    inputs::UnitRange{Int}
    outputs::UnitRange{Int}
    guards::UnitRange{Int}
end

"""
    NetworkPoint(z, x, u, t)

F(z;x,u,t) = 0에 쓰는 대수 미지수, 상태, 입력과 시각 t [s]를 묶는다.
"""
struct NetworkPoint{Z, X, U}
    z::Z
    x::X
    u::U
    t::Float64
end

NetworkPoint(z, x, u, t::Real) = NetworkPoint(z, x, u, Float64(t))

# 포트가 하나인 부품의 두 번째 포트는 기준 절점으로 취급한다.
@inline function port_node(view::LocalView, port)
    if port > length(view.nodes)
        return 0
    end
    return view.nodes[port]
end

@inline function node_value(values, view::LocalView, port)
    node = port_node(view, port)
    if node == 0
        return 0.0
    end
    return values[node]
end

"""
    across(p, view, port)

포트의 위치량 e = z[절점 번호]를 반환한다. 기준 절점은 0이다.
"""
@inline across(p::NetworkPoint, view::LocalView, port) = node_value(p.z, view, port)

"""
    internal(p, view, k)

부품의 k번째 내부 미지수 z[view.internals[k]]를 읽는다.
"""
@inline internal(p::NetworkPoint, view::LocalView, k) = p.z[view.internals[k]]

"""
    state(p, view, k)

부품의 k번째 상태 x[view.states[k]]를 읽는다.
"""
@inline state(p::NetworkPoint, view::LocalView, k) = p.x[view.states[k]]

"""
    input(p, view, k)

부품의 k번째 입력 u[view.inputs[k]]를 읽는다.
"""
@inline input(p::NetworkPoint, view::LocalView, k) = p.u[view.inputs[k]]

@inline across_difference(p, view) = across(p, view, 1) - across(p, view, 2)

"""
    add_flow!(F, view, port, value)

절점의 보존식 Fᵢ = Σq에 해당 포트로 들어가는 부호 있는 흐름량 q를 더한다.
"""
@inline function add_flow!(F, view::LocalView, port, value)
    node = port_node(view, port)
    if node != 0
        F[node] += value
    end
    return nothing
end

"""
    add_equation!(F, view, k, value)

부품의 k번째 식 잔차에 value를 더한다.
"""
@inline function add_equation!(F, view::LocalView, k, value)
    F[view.internals[k]] += value
    return nothing
end

"""
    add_jacobian!(J, row, column, value)

J[row,column] = ∂Fᵣ/∂z꜀에 value를 더한다. 기준 절점인 행 또는 열 0은 건너뛴다.
"""
@inline function add_jacobian!(J, row, column, value)
    if row != 0 && column != 0
        J[row, column] += value
    end
    return nothing
end

"""
    stamp_conductance!(J, view, positive_port, negative_port, conductance)

q = G(e₊ − e₋)의 위치량 편미분을 두 절점의 보존식에 더한다.
"""
@inline function stamp_conductance!(J, view::LocalView, positive_port, negative_port, conductance)
    positive_node = port_node(view, positive_port)
    negative_node = port_node(view, negative_port)
    add_jacobian!(J, positive_node, positive_node, conductance)
    add_jacobian!(J, positive_node, negative_node, -conductance)
    add_jacobian!(J, negative_node, positive_node, -conductance)
    add_jacobian!(J, negative_node, negative_node, conductance)
    return nothing
end

"""
    stamp_internal_flow!(J, view, positive_port, negative_port, k, factor)

두 절점 보존식의 내부 미지수 zₖ에 대한 편미분 ±∂q/∂zₖ를 더한다.
"""
@inline function stamp_internal_flow!(J, view::LocalView, positive_port, negative_port, k, factor)
    column = view.internals[k]
    add_jacobian!(J, port_node(view, positive_port), column, factor)
    add_jacobian!(J, port_node(view, negative_port), column, -factor)
    return nothing
end

"""
    stamp_across_difference!(J, view, k, positive_port, negative_port)

부품 식 Fₖ = e₊ − e₋ − …의 위치량 열에 +1과 −1을 더한다.
"""
@inline function stamp_across_difference!(J, view::LocalView, k, positive_port, negative_port)
    row = view.internals[k]
    add_jacobian!(J, row, port_node(view, positive_port), 1.0)
    add_jacobian!(J, row, port_node(view, negative_port), -1.0)
    return nothing
end

# 흐름량 원천 q = 지정값. q는 포트 1에서 부품 안으로 들어간다.
@inline function evaluate_through_source!(F, view, value)
    add_flow!(F, view, 1, value)
    add_flow!(F, view, 2, -value)
    return nothing
end

# 소산형 q = G(e₊ − e₋). 추가 흐름량은 위치량에 무관하다.
@inline function evaluate_dissipator!(F, J, view, p, conductance, offset=0.0)
    flow = offset + conductance * across_difference(p, view)
    evaluate_through_source!(F, view, flow)
    stamp_conductance!(J, view, 1, 2, conductance)
    return nothing
end

# 위치량 원천 e₊ − e₋ = value. 내부 미지수는 포트 사이의 흐름량이다.
@inline function evaluate_across_source!(F, J, view, p, value)
    evaluate_through_source!(F, view, internal(p, view, 1))
    stamp_internal_flow!(J, view, 1, 2, 1, 1.0)
    add_equation!(F, view, 1, across_difference(p, view) - value)
    stamp_across_difference!(J, view, 1, 1, 2)
    return nothing
end

# 위치량 저장형 e₊ − e₋ = x₁ + r q. 상태 x₁과 내부 흐름량 q를 쓴다.
@inline function evaluate_across_store!(F, J, view, p, resistance)
    evaluate_through_source!(F, view, internal(p, view, 1))
    stamp_internal_flow!(J, view, 1, 2, 1, 1.0)
    across_drop = resistance * internal(p, view, 1)
    add_equation!(F, view, 1, across_difference(p, view) - across_drop - state(p, view, 1))
    stamp_across_difference!(J, view, 1, 1, 2)
    add_jacobian!(J, view.internals[1], view.internals[1], -resistance)
    return nothing
end

# 흐름량 저장형 q = x₁ + G(e₊ − e₋). 상태 x₁은 저장부의 흐름량이다.
@inline function evaluate_through_store!(F, J, view, p, conductance)
    return evaluate_dissipator!(F, J, view, p, conductance, state(p, view, 1))
end
