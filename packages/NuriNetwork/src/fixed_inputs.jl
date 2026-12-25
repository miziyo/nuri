# 시간에 따라 바뀌지 않는 입력 신호를 부품 안의 값으로 둔다.

"""
    FixedInputs(component, values)

부품의 입력 u마다 신호 대신 일정한 값 `values` (SI)를 넣는다. 입력 포트는 없어진다.

일정한 각속도로 도는 캠은 따라가는 질량의 속도를 정한다: v = Y′(θ) ω. 질량의 가속도 dv/dt에는 dω/dt가 필요하다.
Nuri의 입력 신호는 미분을 주지 않아 이런 회로를 풀지 못한다. 값이 일정하다고 알려 주면 dω/dt = 0이라 풀린다.
신호가 바뀌면 `FilteredInputs`를 쓴다. 모드 (감시 함수)가 있는 부품에는 쓸 수 없다.
"""
struct FixedInputs{C <: Component} <: Component
    component::C
    values::Vector{Float64}

    function FixedInputs(component::C, values) where {C <: Component}
        if !isa(values, AbstractVector) || length(values) != component_inputs(component) || isempty(values)
            throw(ArgumentError("input_values needs one value for each of the $(component_inputs(component)) input signals"))
        end
        if !all(value -> value isa Real && isfinite(value), values)
            throw(ArgumentError("input_values must be finite numbers"))
        end
        if component_guards(component) > 0
            throw(ArgumentError("input_values does not support components with switching modes"))
        end
        return new{C}(component, Float64.(values))
    end
end

port_domains(fixed::FixedInputs) = port_domains(fixed.component)
port_node_suffixes(fixed::FixedInputs) = port_node_suffixes(fixed.component)
port_parameter_group(fixed::FixedInputs, port) = port_parameter_group(fixed.component, port)
domain_parameter_source(fixed::FixedInputs) = domain_parameter_source(fixed.component)
component_states(fixed::FixedInputs) = component_states(fixed.component)
component_internals(fixed::FixedInputs) = component_internals(fixed.component)
initial_internals(fixed::FixedInputs) = initial_internals(fixed.component)
component_inputs(::FixedInputs) = 0
component_outputs(fixed::FixedInputs) = component_outputs(fixed.component)
is_linear(fixed::FixedInputs) = is_linear(fixed.component)
has_state_dependent_coefficients(fixed::FixedInputs) = has_state_dependent_coefficients(fixed.component)
initial_displacement_links(fixed::FixedInputs) = initial_displacement_links(fixed.component)
momentum_states(fixed::FixedInputs) = momentum_states(fixed.component)
initial_across(fixed::FixedInputs) = initial_across(fixed.component)
state_output_range(fixed::FixedInputs) = state_output_range(fixed.component)

function with_domain_parameters(fixed::FixedInputs, port_parameters)
    return FixedInputs(with_domain_parameters(fixed.component, port_parameters), fixed.values)
end

function derived_displacement_links(fixed::FixedInputs, port_displacements)
    return derived_displacement_links(fixed.component, port_displacements)
end

initial_states(fixed::FixedInputs, port_displacements) = initial_states(fixed.component, port_displacements)

# 안쪽 부품이 볼 번호와 점. 입력 자리에 일정한 값을 넣는다.
@inline function inner_view(fixed::FixedInputs, view)
    return LocalView(view.nodes, view.internals, view.states, 1:length(fixed.values), view.outputs, view.guards)
end

@inline inner_point(fixed::FixedInputs, point) = NetworkPoint(point.z, point.x, fixed.values, point.t)

@inline function evaluate!(residual, jacobian, fixed::FixedInputs, view, point, mode)
    return evaluate!(residual, jacobian, fixed.component, inner_view(fixed, view), inner_point(fixed, point), mode)
end

@inline function time_derivative!(residual_rate, fixed::FixedInputs, view, point, mode)
    return time_derivative!(residual_rate, fixed.component, inner_view(fixed, view), inner_point(fixed, point), mode)
end

@inline function state_derivatives!(dx, fixed::FixedInputs, view, point, mode)
    return state_derivatives!(dx, fixed.component, inner_view(fixed, view), inner_point(fixed, point), mode)
end

@inline function component_outputs!(y, fixed::FixedInputs, view, point, mode)
    return component_outputs!(y, fixed.component, inner_view(fixed, view), inner_point(fixed, point), mode)
end

@inline function state_component_outputs!(y, fixed::FixedInputs, view, point, mode)
    return state_component_outputs!(y, fixed.component, inner_view(fixed, view), inner_point(fixed, point), mode)
end

@inline function newton_step_scale(fixed::FixedInputs, view, point, step)
    return newton_step_scale(fixed.component, inner_view(fixed, view), inner_point(fixed, point), step)
end

@inline function limit_newton_step!(fixed::FixedInputs, view, point, step)
    return limit_newton_step!(fixed.component, inner_view(fixed, view), inner_point(fixed, point), step)
end
