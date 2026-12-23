# 풀이의 결과를 화면이 그릴 표면의 값으로 바꾼다. 풀이 프로세스가 실행 폴더의 view/에 쓰고, 조작 result_field가 읽는다.

const LARGEST_FIELD_VERTICES = 120_000
# 표면 전체를 고르게 나눌 때의 삼각형 수.
const EVEN_FIELD_TRIANGLES = 12_000
# 이웃한 두 점의 응력이 가장 큰 값의 이 비율보다 많이 다르면 사이를 나눈다.
const FIELD_STEP = 0.04
# 값이 없는 점의 응력. 진짜 von Mises 응력은 0보다 작을 수 없다.
const NO_STRESS_PA = -1.0

"""
    SurfaceField(solution, catalog)

형상의 면을 잘게 나누고 점마다 변위와 von Mises 응력을 잰 표면. `sample(point, normal)`이 `(변위, 응력)`이나 `nothing`을 준다.
"""
struct SurfaceField
    origin_m::NTuple{3, Float64}
    points::Vector{NTuple{3, Float64}}  # 형상의 좌표 (m)
    normals::Vector{NTuple{3, Float64}}
    vertex_face::Vector{UInt32}
    triangles::Vector{NTuple{3, UInt32}} # 꼭짓점 번호 (0부터)
    edges::Vector{NTuple{2, UInt32}}
    displacements_m::Vector{NTuple{3, Float64}}
    stresses_pa::Vector{Float64}
end

grouped(values, count) = [ntuple(index -> values[start + index], count) for start in 0:count:(length(values) - count)]

"""
    surface_field(catalog, sample; limit_pa=Inf, smallest_m=0.0) -> SurfaceField

면 목록 `catalog`의 표면을 나누며 `sample(point, normal)`로 값을 잰다. 먼저 고르게 나누고, 응력이 급히 바뀌는 자리를 더 나눈다.
`limit_pa`보다 큰 응력은 같은 값으로 본다 (이론 응력이 무한대인 자리만 끝없이 나누지 않게). `smallest_m`보다 짧은 변은 응력 때문에 나누지 않는다.
"""
function surface_field(catalog::NuriGeometry.FaceCatalog, sample; limit_pa::Real=Inf, smallest_m::Real=0.0)
    mesh = surface_mesh(catalog)
    normals = [unit_vector(value[1:3]) for value in grouped(Float64.(mesh.normals), 4)]
    field = SurfaceField(mesh.origin_m, [point .+ mesh.origin_m for point in grouped(Float64.(mesh.positions), 3)], normals, copy(mesh.vertex_face),
                         grouped(mesh.triangles, 3), grouped(mesh.edges, 2), NTuple{3, Float64}[], Float64[])
    area_m2 = sum(face -> face.area_m2, catalog.faces)
    even_m = sqrt(4 / sqrt(3) * area_m2 / EVEN_FIELD_TRIANGLES)
    edge_length(first, second) = sqrt(sum(abs2, field.points[first] .- field.points[second]))
    while length(field.points) < LARGEST_FIELD_VERTICES && split_edges!((first, second) -> edge_length(first, second) > even_m, field)
    end
    sample_new_points!(field, sample)
    for turn in 1:8
        largest_pa = min(maximum(field.stresses_pa; init=0.0), limit_pa)
        seen(vertex) = min(field.stresses_pa[vertex], limit_pa)
        is_steep(first, second) = edge_length(first, second) > smallest_m && abs(seen(first) - seen(second)) > FIELD_STEP * largest_pa
        if length(field.points) > LARGEST_FIELD_VERTICES || !split_edges!(is_steep, field)
            break
        end
        sample_new_points!(field, sample)
    end
    move_with_nearest!(field)
    return field
end

# 값을 재지 못한 점 (지운 작은 특징의 면)은 가장 가까운 점의 변위로 함께 움직이게 한다. 응력은 NO_STRESS_PA로 둔다.
function move_with_nearest!(field::SurfaceField)
    known = findall(!=(NO_STRESS_PA), field.stresses_pa)
    if isempty(known)
        return
    end
    for vertex in findall(==(NO_STRESS_PA), field.stresses_pa)
        nearest = argmin(other -> sum(abs2, field.points[other] .- field.points[vertex]), known)
        field.displacements_m[vertex] = field.displacements_m[nearest]
    end
end

unit_vector(value) = value ./ max(sqrt(sum(abs2, value)), floatmin(Float64))

# `wanted(꼭짓점, 꼭짓점)`이 참인 변의 가운데에 점을 넣어 삼각형을 나눈다. 변을 함께 쓰는 삼각형이 같은 점을 쓰므로 틈이 생기지 않는다.
function split_edges!(wanted, field::SurfaceField)
    middles = Dict{NTuple{2, UInt32}, UInt32}()
    middle_of(a, b) = get!(middles, minmax(a, b)) do
        first, second = a + 1, b + 1
        if !wanted(first, second)
            return typemax(UInt32)
        end
        push!(field.points, (field.points[first] .+ field.points[second]) ./ 2)
        push!(field.normals, unit_vector(field.normals[first] .+ field.normals[second]))
        push!(field.vertex_face, field.vertex_face[first])
        UInt32(length(field.points) - 1)
    end
    triangles = NTuple{3, UInt32}[]
    for corners in field.triangles
        add_split_triangle!(triangles, corners, (middle_of(corners[1], corners[2]), middle_of(corners[2], corners[3]), middle_of(corners[3], corners[1])), field.points)
    end
    edges = NTuple{2, UInt32}[]
    for (a, b) in field.edges
        middle = middle_of(a, b)
        middle == typemax(UInt32) ? push!(edges, (a, b)) : push!(edges, (a, middle), (middle, b))
    end
    copy!(field.triangles, triangles)
    copy!(field.edges, edges)
    return any(!=(typemax(UInt32)), values(middles))
end

# 삼각형 하나를 나눈 변의 수에 따라 1~4개로 바꾼다. `middles`는 변 12, 23, 31의 가운데 점이다 (나누지 않은 변은 typemax).
function add_split_triangle!(triangles, corners, middles, points)
    is_split = map(!=(typemax(UInt32)), middles)
    count_split = count(is_split)
    if count_split == 0
        push!(triangles, corners)
    elseif count_split == 3
        a, b, c = corners
        ab, bc, ca = middles
        push!(triangles, (a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))
    else
        # 나눈 변 하나, 또는 나누지 않은 변 하나가 처음에 오게 돌린다.
        turn = findfirst(value -> value == (count_split == 1), is_split) - 1
        a, b, c = circshift(collect(corners), -turn)
        ab, bc, ca = circshift(collect(middles), -turn)
        if count_split == 1
            push!(triangles, (a, ab, c), (ab, b, c))
        else
            # 네모 a b bc ca를 짧은 대각선으로 나눈다.
            apart(first, second) = sum(abs2, points[first + 1] .- points[second + 1])
            push!(triangles, (ca, bc, c))
            apart(a, bc) < apart(b, ca) ? push!(triangles, (a, b, bc), (a, bc, ca)) : push!(triangles, (a, b, ca), (b, bc, ca))
        end
    end
end

function sample_new_points!(field::SurfaceField, sample)
    first_new = length(field.stresses_pa) + 1
    resize!(field.stresses_pa, length(field.points))
    resize!(field.displacements_m, length(field.points))
    Threads.@threads :greedy for vertex in first_new:length(field.points)
        found = sample(field.points[vertex], field.normals[vertex])
        field.displacements_m[vertex], field.stresses_pa[vertex] = found === nothing ? ((0.0, 0.0, 0.0), NO_STRESS_PA) : found
    end
end

function field_arrays(field::SurfaceField)
    flat(values, type) = type[part for value in values for part in value]
    normals = Int8[part for value in field.normals for part in (round.(Int8, 127 .* value)..., Int8(0))]
    return ("positions" => flat((point .- field.origin_m for point in field.points), Float32), "normals" => normals, "vertex_face" => field.vertex_face,
            "triangles" => flat(field.triangles, UInt32), "edges" => flat(field.edges, UInt32),
            "displacement" => flat(field.displacements_m, Float32), "von_mises" => Float32.(field.stresses_pa))
end

# ---- 풀이 프로세스가 쓰는 쪽 ----

"""
    write_result_view(folder, case, result, object)

결과를 화면이 그릴 파일로 쓴다: `view/surface.bin`과 `view/surface.json`. 그릴 줄 모르는 결과면 아무것도 쓰지 않는다. `object`는 `result_record`의 값이다.
"""
write_result_view(folder, case, result, object) = nothing

function write_result_view(folder, case, result::NuriSolid3D.StaticResult, object)
    catalog = try
        NuriGeometry.boundary_faces(NuriGeometry.shape_from_table(case.params["geometry"]))
    catch exception
        exception isa ArgumentError ? (return nothing) : rethrow() # 기본 도형에는 면 번호가 없다.
    end
    sampler = NuriSolid3D.SurfaceSampler(result.solution)
    limit_pa = only(entry["value"] for entry in object["quantities"] if entry["name"] == "max_von_mises")
    field = surface_field(catalog, (point, normal) -> NuriSolid3D.sample_surface(sampler, point, normal);
                          limit_pa=limit_pa, smallest_m=NuriSolid3D.smallest_element_size(result.solution.problem.mesh) / 2)
    bytes, arrays = array_bytes(field_arrays(field))
    write_whole(joinpath(folder, "view", "surface.bin"), bytes)
    write_whole(joinpath(folder, "view", "surface.json"),
                json_text(record("origin_m" => field.origin_m, "arrays" => arrays, "vertex_count" => length(field.points), "triangle_count" => length(field.triangles),
                                 "fields" => [record("name" => "von_mises", "unit" => "Pa", "limit" => limit_pa),
                                              record("name" => "displacement", "unit" => "m", "limit" => maximum(value -> sqrt(sum(abs2, value)), field.displacements_m))])))
    return nothing
end

# ---- 조작 ----

function result_field(project::Project, input)
    folder = run_folder(project, input["run_id"])
    description = joinpath(folder, "view", "surface.json")
    if !isfile(description)
        throw(OperationError("no_result", "이 실행에는 화면에 그릴 표면의 값이 없습니다"; where="run_id",
                             hint="끝난 구조 해석 (solid3d_static)에만 있습니다. 숫자는 result_read로 보십시오."))
    end
    stored = read_record_file(description)
    return record("run_id" => input["run_id"], "data_file" => shown_path(project, joinpath(folder, "view", "surface.bin")),
                  (name => stored[name] for name in ("origin_m", "arrays", "vertex_count", "triangle_count", "fields"))...)
end
