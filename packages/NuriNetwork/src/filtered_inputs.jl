# 입력 신호를 1차 필터의 상태로 바꿔, 입력이 정하는 종속 상태의 시간 미분을 구할 수 있게 한다.

"""
    FilteredInputs(component, time_constant_s)

부품의 입력 u마다 1차 필터 τ df/dt = u − f를 두고, 부품 식에는 u 대신 필터 상태 f를 넣는다.

힘 원천이 질량 없이 스프링을 직접 누르면 스프링 변위 x = f/k가 입력으로 정해진다. 이때 dx/dt = (df/dt)/k에는
입력의 시간 미분이 필요하다. Nuri의 입력 신호는 미분을 주지 않으므로 필터의 df/dt = (u − f)/τ를 쓴다.
Simscape의 Simulink-PS Converter에 있는 "Filter input"과 같은 방법이다.
f는 u를 약 τ만큼 늦게 따라간다. 필터는 f(0) = 0에서 시작한다. 그래서 처음부터 큰 힘을 주는 입력도 힘이 0인 스프링과
맞고, 스프링은 몇 τ 안에 그 힘에 맞는 길이가 된다.

`component`는 입력이 있고 모드 (감시 함수)가 없는 부품이다. `time_constant_s`는 τ > 0 [s]다.
상태는 부품의 상태 뒤에 필터 상태를 입력 순서로 둔다.
"""
struct FilteredInputs{C <: Component} <: Component
    component::C
    time_constant_s::Float64

    function FilteredInputs(component::C, time_constant_s) where {C <: Component}
        is_positive_time = time_constant_s isa Real && isfinite(time_constant_s) && time_constant_s > 0
        if !is_positive_time
            throw(ArgumentError("input_filter must be a positive time [s]"))
        end
        if component_inputs(component) == 0
            throw(ArgumentError("input_filter needs a component with input signals"))
        end
        if component_guards(component) > 0
            throw(ArgumentError("input_filter does not support components with switching modes"))
        end
        return new{C}(component, time_constant_s)
    end
end

port_domains(filtered::FilteredInputs) = port_domains(filtered.component)
port_node_suffixes(filtered::FilteredInputs) = port_node_suffixes(filtered.component)
port_parameter_group(filtered::FilteredInputs, port) = port_parameter_group(filtered.component, port)
domain_parameter_source(filtered::FilteredInputs) = domain_parameter_source(filtered.component)
component_states(filtered::FilteredInputs) = component_states(filtered.component) + component_inputs(filtered.component)
component_internals(filtered::FilteredInputs) = component_internals(filtered.component)
initial_internals(filtered::FilteredInputs) = initial_internals(filtered.component)
component_inputs(filtered::FilteredInputs) = component_inputs(filtered.component)
component_outputs(filtered::FilteredInputs) = component_outputs(filtered.component)
is_linear(filtered::FilteredInputs) = is_linear(filtered.component)
has_state_dependent_coefficients(filtered::FilteredInputs) = has_state_dependent_coefficients(filtered.component)
initial_displacement_links(filtered::FilteredInputs) = initial_displacement_links(filtered.component)
momentum_states(filtered::FilteredInputs) = momentum_states(filtered.component)

function with_domain_parameters(filtered::FilteredInputs, port_parameters)
    return FilteredInputs(with_domain_parameters(filtered.component, port_parameters), filtered.time_constant_s)
end

function derived_displacement_links(filtered::FilteredInputs, port_displacements)
    return derived_displacement_links(filtered.component, port_displacements)
end

function initial_states(filtered::FilteredInputs, port_displacements)
    return [initial_states(filtered.component, port_displacements); zeros(component_inputs(filtered.component))]
end

# 필터 상태의 전체 번호.
@inline function filter_states(filtered::FilteredInputs, view)
    return last(view.states)-component_inputs(filtered.component)+1:last(view.states)
end

# 안쪽 부품이 볼 번호와 점. 입력 자리에 상태 벡터를 넣어 입력 번호가 필터 상태를 가리키게 한다.
@inline function inner_view(filtered::FilteredInputs, view)
    filters = filter_states(filtered, view)
    return LocalView(view.nodes, view.internals, first(view.states):first(filters)-1, filters, view.outputs, view.guards)
end

@inline inner_point(point) = NetworkPoint(point.z, point.x, point.x, point.t)

@inline function evaluate!(residual, jacobian, filtered::FilteredInputs, view, point, mode)
    return evaluate!(residual, jacobian, filtered.component, inner_view(filtered, view), inner_point(point), mode)
end

@inline function time_derivative!(residual_rate, filtered::FilteredInputs, view, point, mode)
    return time_derivative!(residual_rate, filtered.component, inner_view(filtered, view), inner_point(point), mode)
end

@inline function state_derivatives!(dx, filtered::FilteredInputs, view, point, mode)
    state_derivatives!(dx, filtered.component, inner_view(filtered, view), inner_point(point), mode)
    for (i, state_index) in enumerate(filter_states(filtered, view))
        dx[state_index] = (input(point, view, i) - point.x[state_index]) / filtered.time_constant_s
    end
    return nothing
end

@inline function component_outputs!(y, filtered::FilteredInputs, view, point, mode)
    return component_outputs!(y, filtered.component, inner_view(filtered, view), inner_point(point), mode)
end

@inline function newton_step_scale(filtered::FilteredInputs, view, point, step)
    return newton_step_scale(filtered.component, inner_view(filtered, view), inner_point(point), step)
end

@inline function limit_newton_step!(filtered::FilteredInputs, view, point, step)
    return limit_newton_step!(filtered.component, inner_view(filtered, view), inner_point(point), step)
end
