# 두꺼운 벽을 가진 관의 2차원 축대칭 기준해. 유체와 벽을 함께 푼다. 정상 (작업 126)과 시간 변화 (작업 135)의 벤치마크가 함께 쓴다.
# 길이는 D, 속도는 평균 속도 U, 온도는 0 (들어오는 유체)에서 1 (바깥 면)이다. 관의 길이는 4 D다.
using LinearAlgebra
using SparseArrays

const OUTER_RADIUS = 0.8        # D로 나눈 값

"""
    thick_pipe_equations(ratio, peclet) -> (matrix, source, fluid_volumes, solid_volumes, read)

정상 상태의 식 `matrix` T = `source`, 칸마다의 부피 (π D³로 나눈 값), 해에서 (출구의 평균 온도, 안쪽 벽의 평균 온도)를 읽는 함수 `read`.
`ratio`는 고체와 유체의 열전도율 비다. 유체는 속도 2U (1 − 4r²)로 흐르고 앞뒤에 단열인 관을 0.3 D씩 잇는다.
고체는 0 < x < 4 D에만 있고 양 끝은 단열이다.
"""
function thick_pipe_equations(ratio::Real, peclet::Real; fluid_rings=50, solid_rings=20, smallest=0.004, extension=0.3, total=4.0)
    fluid_edges = 0.5 .* tanh.(1.8 .* range(0, 1; length=fluid_rings + 1)) ./ tanh(1.8)
    edges = [fluid_edges; range(0.5, OUTER_RADIUS; length=solid_rings + 1)[2:end]]
    rings = length(edges) - 1
    middles = (edges[1:end-1] .+ edges[2:end]) ./ 2
    up, half = growing_steps(extension, smallest), growing_steps(total / 2, smallest)
    stations = [-reverse(up); half[2:end]; (total .- reverse(half))[2:end]; (total .+ up)[2:end]]
    places = (stations[1:end-1] .+ stations[2:end]) ./ 2
    columns_count = length(places)
    number(i, j) = (j - 1) * columns_count + i
    is_fluid(j) = j <= fluid_rings
    exists(i, j) = is_fluid(j) || 0 < places[i] < total
    area = edges[2:end] .^ 2 .- edges[1:end-1] .^ 2
    speed = [is_fluid(j) ? 2 * (area[j] - 2 * (edges[j+1]^4 - edges[j]^4)) / area[j] : 0.0 for j in 1:rings]
    diffusivity(j) = (is_fluid(j) ? 1.0 : ratio) / peclet
    rows, columns, entries = Int[], Int[], Float64[]
    source = zeros(columns_count * rings)
    add(row, column, value) = (push!(rows, row); push!(columns, column); push!(entries, value))
    for j in 1:rings, i in 1:columns_count
        own = number(i, j)
        if !exists(i, j)
            add(own, own, 1.0)
            continue
        end
        if i > 1 && exists(i - 1, j)
            share = (stations[i] - places[i-1]) / (places[i] - places[i-1])
            conductance = diffusivity(j) * area[j] / (places[i] - places[i-1])
            add(own, own, conductance - speed[j] * area[j] * share)
            add(own, number(i - 1, j), -conductance - speed[j] * area[j] * (1 - share))
        end
        if i < columns_count && exists(i + 1, j)
            share = (stations[i+1] - places[i]) / (places[i+1] - places[i])
            conductance = diffusivity(j) * area[j] / (places[i+1] - places[i])
            add(own, own, conductance + speed[j] * area[j] * (1 - share))
            add(own, number(i + 1, j), speed[j] * area[j] * share - conductance)
        elseif i == columns_count
            add(own, own, speed[j] * area[j])
        end
        step = stations[i+1] - stations[i]
        for (other, edge) in ((j - 1, j), (j + 1, j + 1))
            if 1 <= other <= rings && exists(i, other)
                resistance = abs(edges[edge] - middles[j]) / diffusivity(j) + abs(edges[edge] - middles[other]) / diffusivity(other)
                add(own, own, 2 * edges[edge] * step / resistance)
                add(own, number(i, other), -2 * edges[edge] * step / resistance)
            end
        end
        if j == rings
            conductance = 2 * edges[end] * step * diffusivity(j) / (edges[end] - middles[end])
            add(own, own, conductance)
            source[own] += conductance
        end
    end
    lengths = stations[2:end] .- stations[1:end-1]
    # 앞뒤에 이은 관은 열을 저장하지 않는다. 실제 형상에 없는 부분이다.
    volumes = [0 < places[i] < total ? area[j] * lengths[i] : 0.0 for i in 1:columns_count, j in 1:rings]
    matrix = sparse(rows, columns, entries)

    # 유출 끝의 평균 온도와 안쪽 벽의 평균 온도
    function read(solution)
        temperature = reshape(solution, columns_count, rings)
        inner = 1:fluid_rings
        outlet = dot(temperature[end, inner], area[inner] .* speed[inner]) / sum(area[inner] .* speed[inner])
        # 안쪽 벽의 온도: 두 고리 사이의 열저항으로 나눈다.
        a, b = fluid_rings, fluid_rings + 1
        from_fluid, from_solid = (0.5 - middles[a]) / diffusivity(a), (middles[b] - 0.5) / diffusivity(b)
        along = findall(x -> 0 < x < total, places)
        wall = [(temperature[i, a] * from_solid + temperature[i, b] * from_fluid) / (from_fluid + from_solid) for i in along]
        return outlet, dot(wall, lengths[along]) / sum(lengths[along])
    end
    return (matrix=matrix, source=source, fluid_volumes=vec(volumes .* [is_fluid(j) for _ in 1:columns_count, j in 1:rings]),
            solid_volumes=vec(volumes .* [!is_fluid(j) for _ in 1:columns_count, j in 1:rings]), read=read)
end

"""
    thick_pipe_reference(ratio, peclet) -> (출구의 평균 온도, 안쪽 벽의 평균 온도)

정상 상태의 기준해.
"""
function thick_pipe_reference(ratio::Real, peclet::Real; settings...)
    equations = thick_pipe_equations(ratio, peclet; settings...)
    return equations.read(equations.matrix \ equations.source)
end

"""
    thick_pipe_history(ratio, peclet, capacity_ratio, times; steps_per_time) -> [(출구의 평균 온도, 안쪽 벽의 평균 온도), …]

온도가 0인 관의 바깥 면이 시각 0에 1이 된 뒤의 온도. 시각은 D/U로 나눈 값이고 간격이 고르다. `capacity_ratio`는 고체와 유체의 ρc 비다.
한 간격을 `steps_per_time`으로 나눠 푼다. 처음 네 단계는 후방 오일러 (반 간격 두 번씩), 그 뒤는 사다리꼴 식이다 (2차).
"""
function thick_pipe_history(ratio::Real, peclet::Real, capacity_ratio::Real, times; steps_per_time::Integer=20, settings...)
    equations = thick_pipe_equations(ratio, peclet; settings...)
    dt = step(times) / steps_per_time
    storage = Diagonal((equations.fluid_volumes .+ capacity_ratio .* equations.solid_volumes) ./ dt)
    # 저장하지 않는 칸의 식은 늘 새 시각의 값으로 푼다.
    stores = diag(storage) .> 0
    half = Diagonal(ifelse.(stores, 0.5, 1.0))
    middle_step, euler_step = lu(sparse(storage) + half * equations.matrix), lu(2 * sparse(storage) + equations.matrix)
    temperature = zeros(length(equations.source))
    results = Tuple{Float64, Float64}[]
    for number in 1:(length(times) * steps_per_time)
        if number <= 4
            for _ in 1:2
                temperature = euler_step \ (2 * storage * temperature + equations.source)
            end
        else
            old = equations.matrix * temperature - equations.source
            temperature = middle_step \ (storage * temperature + half * equations.source - ifelse.(stores, 0.5 .* old, 0.0))
        end
        if number % steps_per_time == 0
            push!(results, equations.read(temperature))
        end
    end
    return results
end

function growing_steps(total, smallest)
    places, step = [0.0], smallest
    while places[end] < total
        push!(places, places[end] + step)
        step = min(1.06 * step, 0.03)
    end
    return places .* (total / places[end])
end
