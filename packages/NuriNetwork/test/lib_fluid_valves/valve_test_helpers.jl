# lib_fluid_valves 시험이 함께 쓰는 도우미: 부품 하나의 국소 평가와 야코비안 차분 검사.

"""
    valve_local_view(component)

포트 n개, 내부 미지수, 상태, 입력을 차례로 놓은 국소 보기를 만든다. 포트 i는 절점 i다.
"""
function valve_local_view(component)
    port_count = length(port_domains(component))
    internal_count = component_internals(component)
    return LocalView(collect(1:port_count), port_count + 1:port_count + internal_count,
        1:component_states(component), 1:component_inputs(component), 1:0, 1:component_guards(component))
end

"""
    valve_residual(component, across_values; internals=Float64[], states=Float64[], inputs=Float64[])

포트 위치량과 내부 미지수, 상태, 입력을 넣고 잔차와 야코비안을 반환한다.
포트 절점의 잔차는 그 포트로 부품에 들어가는 흐름량이다.
"""
function valve_residual(component, across_values; internals=Float64[], states=Float64[], inputs=Float64[])
    view = valve_local_view(component)
    z = vcat(Float64.(across_values), Float64.(internals))
    point = NetworkPoint(z, Float64.(states), Float64.(inputs), 0.0)
    residual = zeros(length(z))
    jacobian = zeros(length(z), length(z))
    evaluate!(residual, jacobian, component, view, point, initial_mode(component))
    return residual, jacobian
end

"""
    check_valve_jacobian(component, across_values; internals=Float64[], states=Float64[], inputs=Float64[],
        rtol=1e-6, relative_step=1e-6)

해석 야코비안을 중앙 차분과 비교한다. 차분 간격은 relative_step max(|zᵢ|, max|z|) + 1e-9다.
"""
function check_valve_jacobian(component, across_values; internals=Float64[], states=Float64[], inputs=Float64[],
        rtol=1e-6, relative_step=1e-6)
    z = vcat(Float64.(across_values), Float64.(internals))
    residual, jacobian = valve_residual(component, across_values; internals, states, inputs)
    difference = zeros(length(z), length(z))
    for i in eachindex(z)
        step = relative_step * max(abs(z[i]), maximum(abs, z)) + 1e-9
        upper_z = copy(z)
        lower_z = copy(z)
        upper_z[i] += step
        lower_z[i] -= step
        count = length(across_values)
        upper, _ = valve_residual(component, upper_z[1:count]; internals=upper_z[count + 1:end], states, inputs)
        lower, _ = valve_residual(component, lower_z[1:count]; internals=lower_z[count + 1:end], states, inputs)
        difference[:, i] = (upper - lower) / (2 * step)
    end
    scale = maximum(abs, jacobian) + eps()
    @test maximum(abs.(jacobian - difference)) <= rtol * scale
    return nothing
end
