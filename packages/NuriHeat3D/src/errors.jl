# 정확해와의 오차 노름과 관측 수렴 차수 (검증용).

"""
    l2_error(space, all_values, exact) -> Float64

‖T_h − T‖_{L²(Ω)} = (∫_Ω (T_h − T)² dx)^{1/2} (K·m^{3/2}). `exact(x)`는 정확해 함수다.
"""
function l2_error(space::Q1Space, all_values::AbstractVector, exact)
    total = 0.0
    for element_number in 1:element_count(space)
        h = space.element_sizes[element_number]
        corner = space.element_corners[element_number]
        nodal = element_values(space, all_values, element_number)
        quadrature = space.quadratures[element_number]
        for (xi, weight) in zip(quadrature.volume_points, quadrature.volume_weights)
            values = q1_shape_values(xi)
            approximate = sum(values[vertex] * nodal[vertex] for vertex in 1:8)
            x = add3(corner, scale3(xi, h))
            total += weight * (approximate - exact(x))^2
        end
    end
    return sqrt(total)
end

"""
    h1_seminorm_error(space, all_values, exact_gradient) -> Float64

|T_h − T|_{H¹(Ω)} = (∫_Ω |∇T_h − ∇T|² dx)^{1/2}. `exact_gradient(x)`는 정확해 기울기 (튜플 3개)다.
"""
function h1_seminorm_error(space::Q1Space, all_values::AbstractVector, exact_gradient)
    total = 0.0
    for element_number in 1:element_count(space)
        h = space.element_sizes[element_number]
        corner = space.element_corners[element_number]
        nodal = element_values(space, all_values, element_number)
        quadrature = space.quadratures[element_number]
        for (xi, weight) in zip(quadrature.volume_points, quadrature.volume_weights)
            gradients = q1_shape_gradients(xi, h)
            approximate = (0.0, 0.0, 0.0)
            for vertex in 1:8
                approximate = add3(approximate, scale3(gradients[vertex], nodal[vertex]))
            end
            x = add3(corner, scale3(xi, h))
            difference = sub3(approximate, point3(exact_gradient(x)))
            total += weight * dot3(difference, difference)
        end
    end
    return sqrt(total)
end

"""
    observed_orders(sizes, errors) -> Vector{Float64}

연속한 격자 쌍의 관측 차수 p = log(e₁/e₂) / log(h₁/h₂).
"""
function observed_orders(sizes::AbstractVector, errors::AbstractVector)
    orders = Float64[]
    for index in 1:(length(sizes) - 1)
        push!(orders, log(errors[index] / errors[index + 1]) / log(sizes[index] / sizes[index + 1]))
    end
    return orders
end
