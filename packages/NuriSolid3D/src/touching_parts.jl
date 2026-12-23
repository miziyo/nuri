# 풀기 전에 조립품에서 맞닿거나 겹치거나 가까운 부품의 쌍과 그 면을 찾는다. 격자를 만들지 않고 형상만 본다.

"""
    TouchingParts

가까이 마주 보는 두 부품.

- `part_a`, `part_b`: 부품 번호. `faces_a`, `faces_b`: 마주 보는 면의 번호 (부품 안의 번호).
- `lowest_gap_m`, `highest_gap_m`: 마주 보는 면 사이의 가장 작은 틈과 가장 큰 틈. 음수는 겹친 길이다 (억지 끼움).
- `area_m2`: `search_distance_m` 안에서 마주 보는 넓이. `touching_area_m2`: 그 가운데 붙임으로 이을 만큼 가까운 넓이.
- `state`: `:overlapping` (겹친 곳이 있음), `:touching` (맞닿음), `:near` (떨어져 있음).
"""
struct TouchingParts
    part_a::Int
    part_b::Int
    faces_a::Vector{Int}
    faces_b::Vector{Int}
    lowest_gap_m::Float64
    highest_gap_m::Float64
    area_m2::Float64
    touching_area_m2::Float64
    search_distance_m::Float64
    state::Symbol
end

# 마주 보는 면의 표본 하나: 면 번호, 넓이, 틈, 틈의 오차.
const FacingSample = NamedTuple{(:face, :area_m2, :gap_m, :error_m), Tuple{Int, Float64, Float64, Float64}}

# 표본 삼각형의 가장 긴 변 / √(살필 넓이).
const FACING_SAMPLE_RATIO = 0.06
# 마주 본 넓이가 전체의 이 비율보다 작은 면은 모서리에 걸친 것으로 보고 뺀다.
const SMALLEST_FACE_SHARE = 0.01

"""
    touching_parts(params) -> (names, face_counts, pairs)

접촉 케이스의 표 `params`에서 부품의 이름, 부품마다의 면의 수, 가까운 쌍 (`TouchingParts`)을 찾는다. 재료, 고정, 하중은 쓰지 않는다.
찾는 거리는 떨어질 수 있는 접촉이 쓰는 거리와 같다: 작은 쪽 요소 크기다. 자유도가 한도를 넘어 풀이가 요소를 키우면 풀이는 더 멀리 찾는다.
"""
function touching_parts(params::AbstractDict)
    log = NuriCore.DecisionLog()
    parts = part_shapes!(log, params)
    sizes_m = [part.element_size_m for part in parts]
    shapes = [part.shape for part in parts]
    catalogs = try_boundary_faces.(shapes)
    pairs = TouchingParts[]
    for request in contact_requests!(log, Dict{String, Any}(), Dict{String, Any}(), parts, sizes_m)
        a, b = request.a, request.b
        if catalogs[a] === nothing || catalogs[b] === nothing
            continue # 기본 도형에는 면 번호가 없다.
        end
        found = touching_pair(shapes, catalogs, a, b, min(sizes_m[a], sizes_m[b]), request)
        if found !== nothing
            push!(pairs, found)
        end
    end
    return [part.name for part in parts], [catalog === nothing ? 0 : length(catalog.faces) for catalog in catalogs], pairs
end

# 부품의 형상과 요소 크기. 재료를 아직 정하지 않은 케이스도 받는다.
function part_shapes!(log, params::AbstractDict)
    shapes_only = Dict{String, Any}(name => params[name] for name in ("geometry", "part", "mesh") if haskey(params, name))
    shapes_only["material"] = Dict{String, Any}("youngs_modulus" => 1.0, "poisson_ratio" => 0.0)
    return part_cases!(log, shapes_only)
end

"""
    contact_settings(params) -> DecisionLog

접촉 케이스에서 풀기 전에 아는 자동 설정: 요소 크기 (부품마다 다르면 가장 작은 값), 접촉마다의 찾는 거리와 틈의 허용차.
자유도가 한도를 넘거나 변위가 덜 정해지면 풀이가 요소 크기를 다시 바꾼다.
"""
function contact_settings(params::AbstractDict)
    log = NuriCore.DecisionLog()
    parts = part_shapes!(log, merge(params, Dict{String, Any}("mesh" => Dict{String, Any}())))
    sizes_m = [part.element_size_m for part in parts]
    contact_requests!(log, params, Dict{String, Any}(), parts, sizes_m)
    max_dofs = get(get(params, "mesh", Dict{String, Any}()), "max_dofs", default_contact_dofs(params))
    sizes_text = join(("$(part.name) $(round(1000 * size_m; sigdigits=3)) mm" for (part, size_m) in zip(parts, sizes_m)), ", ")
    push!(log, NuriCore.SettingDecision("mesh.element_size", minimum(sizes_m), :auto, "부품마다 따로 정함: $(sizes_text). 풀 때 자유도가 한도 ($(max_dofs))를 넘으면 작은 요소부터 키움. 변위가 덜 정해지면 한도 안에서 더 줄임"))
    push!(log, NuriCore.SettingDecision("mesh.stress_refinement", false, :auto, "접촉 해석에서는 쓰지 않음"))
    return log
end

function try_boundary_faces(shape::Shape)
    try
        return boundary_faces(shape)
    catch exception
        exception isa ArgumentError ? (return nothing) : rethrow()
    end
end

function touching_pair(shapes, catalogs, a, b, search_distance_m, request::ContactRequest)
    samples_a = facing_samples(shapes[a], catalogs[a], shapes[b], search_distance_m)
    samples_b = facing_samples(shapes[b], catalogs[b], shapes[a], search_distance_m)
    if isempty(samples_a) || isempty(samples_b)
        return nothing
    end
    is_rounding(sample) = abs(sample.gap_m) <= request.gap_tolerance_m + sample.error_m
    gaps_m = [is_rounding(sample) ? 0.0 : sample.gap_m for sample in samples_a]
    lowest_m, highest_m = extrema(gaps_m)
    touching_m2 = sum(sample.area_m2 for sample in samples_a if -request.overlap_distance_m <= sample.gap_m <= request.search_distance_m; init=0.0)
    state = lowest_m < 0 ? :overlapping : touching_m2 > 0 ? :touching : :near
    return TouchingParts(a, b, facing_faces(samples_a), facing_faces(samples_b), lowest_m, highest_m,
                         sum(sample.area_m2 for sample in samples_a), touching_m2, search_distance_m, state)
end

function facing_faces(samples::Vector{FacingSample})
    areas_m2 = Dict{Int, Float64}()
    for sample in samples
        areas_m2[sample.face] = get(areas_m2, sample.face, 0.0) + sample.area_m2
    end
    smallest_m2 = SMALLEST_FACE_SHARE * sum(values(areas_m2))
    return sort!([face for (face, area_m2) in areas_m2 if area_m2 >= smallest_m2])
end

# 도형 `shape`의 표면에서 `other`와 마주 보는 자리. 삼각형을 잘게 나누어 가운데 점마다 바깥 법선을 따라 틈을 잰다 (`find_contact`와 같은 방법).
function facing_samples(shape::Shape, catalog::FaceCatalog, other::Shape, search_distance_m::Real)
    box = expand_box(bounding_box(other), search_distance_m)
    near = [(catalog.vertices[collect(triangle)], face) for (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
            if overlaps_box(catalog.vertices[collect(triangle)], box)]
    if isempty(near)
        return FacingSample[]
    end
    longest_m = FACING_SAMPLE_RATIO * sqrt(sum(triangle_area_m2(corners) for (corners, _) in near))
    pieces = Tuple{NTuple{3, Point3}, Int}[]
    for (corners, face) in near
        add_small_triangles!(pieces, (corners[1], corners[2], corners[3]), face, longest_m, box)
    end
    step_m = 1e-3 * search_distance_m
    found = Vector{Union{Nothing, FacingSample}}(nothing, length(pieces))
    Threads.@threads :greedy for position in eachindex(pieces)
        corners, face = pieces[position]
        across = cross3(sub3(corners[2], corners[1]), sub3(corners[3], corners[1]))
        double_area_m2 = norm3(across)
        if double_area_m2 > 0
            center = scale3(add3(add3(corners[1], corners[2]), corners[3]), 1 / 3)
            x, normal = point_on_surface(shape, center, scale3(across, 1 / double_area_m2), search_distance_m, step_m)
            gap_m = gap_along(other, x, normal, search_distance_m, step_m)
            if gap_m !== nothing
                on_other = add3(x, scale3(normal, gap_m))
                is_exact = exact_surface_plane(other, on_other, scale3(normal, -1.0)) !== nothing
                # STEP의 곡면을 찾지 못한 자리의 틈에는 삼각형 표면의 오차가 있다.
                error_m = is_exact ? 0.0 : surface_tolerance_m(shape) + surface_tolerance_m(other)
                found[position] = (face=face, area_m2=double_area_m2 / 2, gap_m=gap_m + exact_surface_shift(other, on_other, normal), error_m=error_m)
            end
        end
    end
    return FacingSample[sample for sample in found if sample !== nothing]
end

overlaps_box(corners, box) =
    all(axis -> minimum(corner -> corner[axis], corners) <= box.hi[axis] && maximum(corner -> corner[axis], corners) >= box.lo[axis], 1:3)

triangle_area_m2(corners) = norm3(cross3(sub3(corners[2], corners[1]), sub3(corners[3], corners[1]))) / 2

# 가장 긴 변이 `longest_m`보다 짧아질 때까지 그 변의 가운데를 잘라 나눈다. 상자에 닿지 않는 조각은 버린다.
function add_small_triangles!(pieces, corners::NTuple{3, Point3}, face, longest_m, box)
    if !overlaps_box(corners, box)
        return
    end
    lengths_m = ntuple(side -> norm3(sub3(corners[mod1(side + 1, 3)], corners[side])), 3)
    side = argmax(lengths_m)
    if lengths_m[side] <= longest_m
        push!(pieces, (corners, face))
        return
    end
    start, finish, opposite = corners[side], corners[mod1(side + 1, 3)], corners[mod1(side + 2, 3)]
    middle = scale3(add3(start, finish), 0.5)
    add_small_triangles!(pieces, (start, middle, opposite), face, longest_m, box)
    add_small_triangles!(pieces, (middle, finish, opposite), face, longest_m, box)
end
