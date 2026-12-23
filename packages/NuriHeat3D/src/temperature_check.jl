# 풀린 온도를 읽고 믿을 수 있는지 본다: 가장 뜨겁고 찬 자리, 표면의 온도, 칸을 키웠을 때의 변화.

"""
    temperature_extremes(space, temperature_K) -> (lowest=(T, x), highest=(T, x))

형상 안과 표면의 적분점에서 가장 낮은 온도와 가장 높은 온도 (K), 그 자리 (m). 형상 밖으로 나간 절점의 값은 쓰지 않는다.
"""
function temperature_extremes(space::Q1Space, temperature_K::AbstractVector)
    lowest = (Inf, (0.0, 0.0, 0.0))
    highest = (-Inf, (0.0, 0.0, 0.0))
    for element_number in 1:element_count(space)
        h = space.element_sizes[element_number]
        corner = space.element_corners[element_number]
        nodal = element_values(space, temperature_K, element_number)
        quadrature = space.quadratures[element_number]
        for points in (quadrature.volume_points, quadrature.surface_points)
            for xi in points
                value = sum(q1_shape_values(xi) .* nodal)
                if value < lowest[1]
                    lowest = (value, add3(corner, scale3(xi, h)))
                end
                if value > highest[1]
                    highest = (value, add3(corner, scale3(xi, h)))
                end
            end
        end
    end
    return (lowest=lowest, highest=highest)
end

"""
    surface_temperature(space, temperature_K, point) -> Float64 또는 nothing

표면의 점 (m)의 온도 (K). 점이 요소 밖으로 조금 벗어났으면 가까운 요소의 값을 늘여서 잰다. 둘레에 요소가 없으면 (지운 특징의 면) `nothing`이다.
"""
function surface_temperature(space::Q1Space, temperature_K::AbstractVector, point)
    element_number = nearby_element(space, point)
    if element_number == 0
        return nothing
    end
    xi = scale3(sub3(point3(point), space.element_corners[element_number]), 1 / space.element_sizes[element_number])
    return sum(q1_shape_values(xi) .* element_values(space, temperature_K, element_number))
end

"""
    TemperatureChange

칸을 두 배로 키워 다시 풀었을 때 온도가 바뀐 크기 (K).

- `largest_K`: 가장 많이 바뀐 자리의 차이. `point`: 그 자리 (m).
- `highest_K`: 가장 높은 온도의 차이.
- `span_K`: 온도의 범위. 부품의 온도와 경계에 준 온도를 함께 본다.
"""
struct TemperatureChange
    largest_K::Float64
    point::Point3
    highest_K::Float64
    span_K::Float64
end

"""
    coarser_temperature_change(result) -> TemperatureChange

정상 해석을 칸의 크기만 두 배로 한 격자에서 다시 풀어 견준다. 칸이 1/8이라서 시간은 조금만 더 든다.
오차가 h²에 비례하면 원래 격자의 오차는 이 차이의 1/3쯤이다.
"""
function coarser_temperature_change(result::Heat3DCaseResult)
    settings = result.mesh_settings
    coarser = Heat3DMeshSettings(2 * settings.root_size_m, settings.interior_level, settings.surface_level, settings.max_level)
    coarse = solve_steady(result.problem, Q1Space(result.problem, initial_heat_octree(result.problem.shape, coarser)))
    coarse_space = coarse.operator.space
    space = result.space
    largest_K = 0.0
    place = (0.0, 0.0, 0.0)
    for element_number in 1:element_count(space)
        nodal = element_values(space, result.temperature_K, element_number)
        quadrature = space.quadratures[element_number]
        for points in (quadrature.volume_points, quadrature.surface_points)
            for xi in points
                point = add3(space.element_corners[element_number], scale3(xi, space.element_sizes[element_number]))
                other = surface_temperature(coarse_space, coarse.temperature_K, point)
                if other !== nothing
                    difference_K = abs(sum(q1_shape_values(xi) .* nodal) - other)
                    if difference_K > largest_K
                        largest_K = difference_K
                        place = point
                    end
                end
            end
        end
    end
    extremes = temperature_extremes(space, result.temperature_K)
    coarse_extremes = temperature_extremes(coarse_space, coarse.temperature_K)
    given = given_temperatures(result.problem)
    span_K = maximum([given; extremes.highest[1]]) - minimum([given; extremes.lowest[1]])
    return TemperatureChange(largest_K, place, abs(extremes.highest[1] - coarse_extremes.highest[1]), span_K)
end

# 경계에 준 온도와 주위 온도 가운데 상수인 것 (K).
function given_temperatures(problem::HeatProblem3D)
    found = Float64[]
    for condition in problem.boundary_conditions
        value = condition isa TemperatureBC ? condition.temperature_K : condition isa ConvectionBC ? condition.ambient_K : nothing
        if value isa Real
            push!(found, Float64(value))
        end
    end
    return found
end
