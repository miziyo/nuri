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
function surface_temperature(space, temperature_K::AbstractVector, point)
    found = surface_temperatures(space, (temperature_K,), point)
    return found === nothing ? nothing : found[1]
end

"""
    surface_temperatures(space, temperatures_K, point) -> 온도의 묶음 또는 nothing

`surface_temperature`를 여러 시각의 절점 온도 `temperatures_K`에 쓴다. 요소는 한 번만 찾는다.
"""
function surface_temperatures(space::Q1Space, temperatures_K, point)
    element_number = nearby_element(space, point)
    if element_number == 0
        return nothing
    end
    xi = scale3(sub3(point3(point), space.element_corners[element_number]), 1 / space.element_sizes[element_number])
    shape_values = q1_shape_values(xi)
    return map(temperature_K -> sum(shape_values .* element_values(space, temperature_K, element_number)), temperatures_K)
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

# 비정상 해석에서 견줄 시각의 수.
const COMPARED_TIME_COUNT = 5

"""
    coarser_temperature_change(result) -> TemperatureChange

칸의 크기만 두 배로 한 격자에서 다시 풀어 견준다. 칸이 1/8이라서 시간은 조금만 더 든다.
오차가 h²에 비례하면 원래 격자의 오차는 이 차이의 1/3쯤이다. 비정상이면 같은 시간 간격으로 다시 풀고, 처음 $(round(Int, 100 * COMPARED_FROM))%가 지난 뒤의 시각 $(COMPARED_TIME_COUNT)개와 가장 뜨거운 때를 견준다.
"""
function coarser_temperature_change(result::Heat3DCaseResult)
    coarse_space = coarser_space(result.problem, result.mesh_settings)
    space, transient = result.space, result.transient
    if transient === nothing
        temperatures_K = [result.temperature_K]
        coarse_K = [solve_steady(result.problem, coarse_space).temperature_K]
        lowest_K, highest_K = temperature_extremes(space, result.temperature_K)
        given = given_temperatures(result.problem)
        span_K = maximum([given; highest_K[1]]) - minimum([given; lowest_K[1]])
    else
        end_time_s, time_step_s = transient.times_s[end], transient.time_step_s
        first_number = findfirst(>=(COMPARED_FROM * end_time_s), transient.times_s)
        numbers = unique(round.(Int, range(first_number, length(transient.times_s); length=COMPARED_TIME_COUNT)))
        # 가장 뜨거운 때도 견준다. 판정이 그 온도를 쓴다.
        hottest_number = argmax(number -> temperature_extremes(space, transient.temperatures_K[number]).highest[1], eachindex(transient.times_s))
        numbers = hottest_number < first_number ? numbers : sort!(union(numbers, hottest_number))
        steps = round.(Int, transient.times_s[numbers] ./ time_step_s)
        coarse = solve_transient(assemble_operator(result.problem, coarse_space); end_time_s=end_time_s, time_step_s=time_step_s, save_every=steps[end], saved_steps=steps)
        temperatures_K, coarse_K = transient.temperatures_K[numbers], coarse.temperatures_K[2:end]
        lowest_K, highest_K = temperature_range(transient)
        span_K = highest_K - lowest_K
    end
    largest_K, place = largest_difference(space, temperatures_K, coarse_space, coarse_K)
    hottest(at_space, values_K) = maximum(value_K -> temperature_extremes(at_space, value_K).highest[1], values_K)
    return TemperatureChange(largest_K, place, abs(hottest(space, temperatures_K) - hottest(coarse_space, coarse_K)), span_K)
end

with_double_cells(settings::Heat3DMeshSettings) =
    Heat3DMeshSettings(2 * settings.root_size_m, settings.interior_level, settings.surface_level, settings.max_level)
coarser_space(problem::HeatProblem3D, settings) = Q1Space(problem, initial_heat_octree(problem.shape, with_double_cells(settings)))
coarser_space(assembly::HeatAssembly, settings) = assembly_space(assembly, with_double_cells.(settings))

# 두 격자의 온도가 가장 많이 다른 크기 (K)와 그 자리. 온도는 견줄 시각마다 하나다.
function largest_difference(space::Q1Space, temperatures_K, coarse_space::Q1Space, coarse_K)
    largest_K = 0.0
    place = (0.0, 0.0, 0.0)
    for element_number in 1:element_count(space)
        nodal = [element_values(space, temperature_K, element_number) for temperature_K in temperatures_K]
        quadrature = space.quadratures[element_number]
        for points in (quadrature.volume_points, quadrature.surface_points)
            for xi in points
                point = add3(space.element_corners[element_number], scale3(xi, space.element_sizes[element_number]))
                others = surface_temperatures(coarse_space, coarse_K, point)
                if others !== nothing
                    shape_values = q1_shape_values(xi)
                    difference_K = maximum(abs(sum(shape_values .* values) - other) for (values, other) in zip(nodal, others))
                    if difference_K > largest_K
                        largest_K = difference_K
                        place = point
                    end
                end
            end
        end
    end
    return largest_K, place
end

# 경계에 준 온도와 주위 온도 (K). 시간에 따라 변하면 가장 낮은 값과 높은 값이다.
function given_temperatures(problem::HeatProblem3D)
    found = Float64[]
    for condition in problem.boundary_conditions
        value = condition isa TemperatureBC ? condition.temperature_K : condition isa Union{ConvectionBC, RadiationBC, CavityRadiationBC} ? condition.ambient_K : nothing
        range_K = value_range(value)
        if range_K !== nothing
            append!(found, range_K)
        end
    end
    return found
end
