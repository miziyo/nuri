# 밸브 블록이 여러 포트 사이에 흐름 경로를 더하는 도우미를 정의한다.
# 경로 하나의 흐름량 q는 포트 `port_from`에서 부품으로 들어가 포트 `port_to`로 나간다.

"""
    add_path_flow!(residual, jacobian, view, port_from, port_to, flow, slope_from, slope_to)

포트 `port_from`과 `port_to` 사이의 경로 흐름량 q를 두 절점의 보존식에 더한다.
절점 `port_from`에는 +q, 절점 `port_to`에는 −q가 들어간다.
`slope_from` = ∂q/∂e_from, `slope_to` = ∂q/∂e_to를 야코비안에 더한다.
"""
@inline function add_path_flow!(residual, jacobian, view, port_from, port_to, flow, slope_from, slope_to)
    add_flow!(residual, view, port_from, flow)
    add_flow!(residual, view, port_to, -flow)
    node_from = port_node(view, port_from)
    node_to = port_node(view, port_to)
    add_jacobian!(jacobian, node_from, node_from, slope_from)
    add_jacobian!(jacobian, node_from, node_to, slope_to)
    add_jacobian!(jacobian, node_to, node_from, -slope_from)
    add_jacobian!(jacobian, node_to, node_to, -slope_to)
    return nothing
end
