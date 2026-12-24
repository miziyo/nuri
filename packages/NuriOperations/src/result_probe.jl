# 끝난 풀이의 한 자리에서 값을 읽는다. 풀이 프로세스가 쓴 표면의 값과 3D 표본 (view/surface.bin)을 쓴다.

# 표면에서 형상의 대각선의 이 비율보다 먼 자리에는 표면의 값을 주지 않는다.
const PROBE_REACH = 0.01
# 거리의 차이가 이보다 작으면 같은 자리로 본다.
const SAME_DISTANCE_M = 1e-12
const LARGEST_PROBE_COUNT = 200
const PROBE_TYPES = Dict(text => type for (type, text) in ARRAY_TYPES)
# 3D 표본에서 읽는 값. 나머지는 표면의 값이다.
const INNER_FIELDS = ("speed", "pressure", "von_mises_inside", "combined_von_mises_inside", "displacement_inside", "temperature_inside", "plastic_strain_inside",
                      "peak_von_mises_inside", "rms_von_mises_inside", "rms_displacement_inside")
const NONNEGATIVE_FIELDS = filter(name -> name ∉ ("pressure", "displacement_inside", "temperature_inside"), INNER_FIELDS)
const OUTSIDE_TEXT = "형상의 바깥이고 표면에서 멀어서 값이 없습니다"

function result_probe(project::Project, input)
    points = probe_points(input["points"])
    field = result_field(project, Dict{String, Any}("run_id" => input["run_id"]))
    arrays = read_arrays(joinpath(run_folder(project, input["run_id"]), "view", "surface.bin"), field["arrays"])
    corners = [ntuple(axis -> Float64(arrays["positions"][start + axis]) + field["origin_m"][axis], 3) for start in 0:3:(length(arrays["positions"]) - 3)]
    lower, upper = [ntuple(axis -> bound(corner -> corner[axis], corners), 3) for bound in (minimum, maximum)]
    reach_m = PROBE_REACH * sqrt(sum(abs2, upper .- lower))
    return record("run_id" => input["run_id"], "times_s" => field["times_s"], "points" => [probe_one(field, arrays, corners, reach_m, point) for point in points])
end

function probe_points(entries)
    if length(entries) > LARGEST_PROBE_COUNT
        throw(OperationError("invalid_input", "한 번에 $(LARGEST_PROBE_COUNT)곳까지 읽습니다"; where="points", hint="나눠서 부르십시오."))
    end
    return map(enumerate(entries)) do (index, entry)
        point = get(entry, "point_m", nothing)
        is_place = point isa AbstractVector && length(point) == 3 && all(value -> value isa Real && isfinite(value), point)
        if !is_place
            throw(OperationError("invalid_input", "자리는 수 세 개 (m)여야 합니다"; where="points[$(index)].point_m", hint="{\"point_m\": [0.01, 0.0, 0.005]}처럼 적으십시오."))
        end
        return ntuple(axis -> Float64(point[axis]), 3)
    end
end

function read_arrays(file, entries)
    bytes = read(file)
    return Dict(entry["name"] => begin
        type = PROBE_TYPES[entry["type"]]
        ltoh.(reinterpret(type, view(bytes, entry["offset"] .+ (1:(entry["length"] * sizeof(type))))))
    end for entry in entries)
end

# 한 자리의 값: 표면에서 가장 가까운 점의 값과, 형상 안이면 3D 표본의 값.
function probe_one(field, arrays, corners, reach_m, point)
    distance_m, vertices, weights = nearest_surface(corners, arrays["triangles"], point, get(arrays, "von_mises", get(arrays, "peak_von_mises", nothing)))
    volume = field["volume"]
    inner = volume === nothing ? nothing : inner_cell(volume, arrays["wall_distance"], point)
    is_inside = inner !== nothing
    entries = JsonRecord[]
    for described in field["fields"]
        name = described["name"]
        history = get(arrays, "$(name)_times", nothing)
        if name in INNER_FIELDS
            if is_inside
                push!(entries, with_history(described, inner_value(described, arrays[name], inner, length(arrays["wall_distance"])), history, length(arrays["wall_distance"]), inner...))
            end
        elseif distance_m <= reach_m
            push!(entries, with_history(described, surface_value(described, arrays, vertices, weights), history, length(arrays["vertex_face"]), vertices, weights))
        end
    end
    location = ntuple(axis -> sum(weights[corner] * corners[vertices[corner]][axis] for corner in 1:3), 3)
    return record("point_m" => point, "surface_point_m" => location, "surface_distance_m" => distance_m, "face" => Int(arrays["vertex_face"][vertices[1]]),
                  "values" => entries, "message" => isempty(entries) ? OUTSIDE_TEXT : nothing)
end

# 시간에 따라 변하는 값이면 시각마다의 값을 더한다 (`history`, 시각은 답의 `times_s`). `stored`는 시각마다 수 `count`개를 차례로 이은 것이다.
function with_history(described, entry, stored, count, numbers, weights)
    if stored === nothing || entry["value"] === nothing
        return entry
    end
    return push!(entry, "history" => [read_value(described, stored, start .+ numbers, weights) for start in 0:count:(length(stored) - count)])
end

# 저장한 수에서 값을 구한다. 유체의 압력은 `base`를 빼고 저장했다.
function read_value(described, stored, numbers, weights)
    value = blend(stored, numbers, weights) + something(get(described, "base", nothing), 0.0)
    # 표면 바깥의 표본에서 이어 온 값이 섞이면 속도, 응력, 영구 변형률이 0보다 조금 작을 수 있다.
    return described["name"] in NONNEGATIVE_FIELDS ? max(value, 0.0) : value
end

# 3D 표본에서 읽은 값 하나. 표본의 점마다 수가 셋이면 변위다.
function inner_value(described, stored, (numbers, weights), count)
    name = described["name"]
    if length(stored) == 3 * count
        parts = ntuple(axis -> blend(stored, 3 .* (numbers .- 1) .+ axis, weights), 3)
        return record("name" => name, "value" => sqrt(sum(abs2, parts)), "vector" => parts, "unit" => described["unit"])
    end
    return with_note(described, read_value(described, stored, numbers, weights))
end

# 판정에서 뺀 자리의 응력은 요소를 줄이면 끝없이 커진다.
function with_note(described, value)
    is_excluded = occursin("von_mises", described["name"]) && value > 1.01 * described["limit"]
    return record("name" => described["name"], "value" => value, "unit" => described["unit"],
                  "message" => is_excluded ? "이론 응력이 무한대인 자리 가까이라서 판정에서 뺀 값입니다" : nothing)
end

# 표면의 값 하나. 변위와 진동 모양은 방향도 준다 (`vector`). 값은 그 크기다.
function surface_value(described, arrays, vertices, weights)
    name, stored = described["name"], arrays[described["name"]]
    if length(stored) == 3 * length(arrays["vertex_face"])
        parts = ntuple(axis -> sum(weights[corner] * stored[3 * (vertices[corner] - 1) + axis] for corner in 1:3), 3)
        return record("name" => name, "value" => sqrt(sum(abs2, parts)), "vector" => parts, "unit" => described["unit"])
    end
    base = get(described, "base", nothing)
    if base === nothing && any(vertex -> stored[vertex] == NO_VALUE, vertices)
        message = name == "contact_pressure" ? "다른 부품과 맞닿지 않은 자리라서 값이 없습니다" : "지운 작은 특징이라 값이 없습니다"
        return record("name" => name, "value" => nothing, "unit" => described["unit"], "message" => message)
    end
    value = sum(weights[corner] * stored[vertices[corner]] for corner in 1:3) + something(base, 0.0)
    return with_note(described, value)
end

# 표면에서 `point`에 가장 가까운 점: (거리, 삼각형의 꼭짓점 번호, 꼭짓점마다의 몫).
# 모서리의 점은 여러 면에 있고, 오목한 모서리에서는 응력이 면마다 다르다. 거리가 같으면 `stresses`가 가장 큰 면을 고른다.
function nearest_surface(corners, triangles, point, stresses)
    best = (Inf, (1, 1, 1), (1.0, 0.0, 0.0))
    stress_at((_, vertices, weights)) = stresses === nothing ? 0.0 : sum(weights[corner] * stresses[vertices[corner]] for corner in 1:3)
    for start in 0:3:(length(triangles) - 3)
        vertices = ntuple(corner -> Int(triangles[start + corner]) + 1, 3)
        weights = nearest_weights(corners[vertices[1]], corners[vertices[2]], corners[vertices[3]], point)
        near = weights[1] .* corners[vertices[1]] .+ weights[2] .* corners[vertices[2]] .+ weights[3] .* corners[vertices[3]]
        distance = sqrt(sum(abs2, near .- point))
        found = (distance, vertices, weights)
        is_same = abs(distance - best[1]) <= SAME_DISTANCE_M
        if is_same ? stress_at(found) > stress_at(best) : distance < best[1]
            best = found
        end
    end
    return best
end

# 삼각형 abc에서 `point`에 가장 가까운 점의 무게중심 좌표. 안쪽이면 수직으로 내린 점, 아니면 가장 가까운 변의 점이다.
function nearest_weights(a, b, c, point)
    along(first, second) = sum(first .* second)
    ab, ac, ap = b .- a, c .- a, point .- a
    d00, d01, d11, d20, d21 = along(ab, ab), along(ab, ac), along(ac, ac), along(ap, ab), along(ap, ac)
    size = d00 * d11 - d01^2
    if size > 0
        v, w = (d11 * d20 - d01 * d21) / size, (d00 * d21 - d01 * d20) / size
        if v >= 0 && w >= 0 && v + w <= 1
            return (1 - v - w, v, w)
        end
    end
    share(first, second) = (edge = second .- first; clamp(along(point .- first, edge) / max(along(edge, edge), floatmin(Float64)), 0.0, 1.0))
    on_ab, on_bc, on_ca = share(a, b), share(b, c), share(c, a)
    candidates = ((1 - on_ab, on_ab, 0.0), (0.0, 1 - on_bc, on_bc), (on_ca, 0.0, 1 - on_ca))
    return argmin(weights -> sum(abs2, weights[1] .* a .+ weights[2] .* b .+ weights[3] .* c .- point), candidates)
end

# `point`가 들어 있는 부품의 표본 여덟 개의 번호와 몫. 부품의 바깥이면 `nothing`이다.
# 겹치게 끼운 부품은 겹친 만큼 같은 자리를 차지한다. 그때는 더 깊이 들어간 부품에서 읽는다.
function inner_cell(volume, distances, point)
    best, deepest_m, start = nothing, 0.0, 0
    for grid in get(volume, "grids", [volume])
        cell = sample_cell(grid, point)
        if cell !== nothing
            numbers = start .+ cell[1]
            distance_m = blend(distances, numbers, cell[2])
            if distance_m < deepest_m
                best, deepest_m = (numbers, cell[2]), distance_m
            end
        end
        start += prod(grid["counts"])
    end
    return best
end

# `point`를 둘러싼 표본 여덟 개의 번호와 몫. 표본의 바깥이면 `nothing`이다.
function sample_cell(volume, point)
    counts, spacing_m = volume["counts"], volume["spacing_m"]
    place = ntuple(axis -> (point[axis] - volume["lower_m"][axis]) / spacing_m, 3)
    if !all(axis -> 0 <= place[axis] <= counts[axis] - 1, 1:3)
        return nothing
    end
    first_cell = ntuple(axis -> min(floor(Int, place[axis]), counts[axis] - 2), 3)
    share = place .- first_cell
    sides = [(i, j, k) for i in 0:1 for j in 0:1 for k in 0:1]
    numbers = [1 + first_cell[1] + i + counts[1] * (first_cell[2] + j + counts[2] * (first_cell[3] + k)) for (i, j, k) in sides]
    weights = [prod(axis -> side[axis] == 1 ? share[axis] : 1 - share[axis], 1:3) for side in sides]
    return numbers, weights
end

blend(values, numbers, weights) = sum(weights[index] * Float64(values[numbers[index]]) for index in eachindex(numbers))
