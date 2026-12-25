# 풀이의 결과를 화면이 그릴 표면의 값으로 바꾼다. 풀이 프로세스가 실행 폴더의 view/에 쓰고, 조작 result_field가 읽는다.

const LARGEST_FIELD_VERTICES = 120_000
# 표면 전체를 고르게 나눌 때의 삼각형 수.
const EVEN_FIELD_TRIANGLES = 12_000
# 이웃한 두 점의 값이 색 막대 길이의 이 비율보다 많이 다르면 사이를 나눈다.
const FIELD_STEP = 0.04
# 잰 값이 없는 점의 값. von Mises 응력과 절대 온도는 0보다 작을 수 없다.
const NO_VALUE = -1.0

"""
    SurfaceField

형상의 면을 잘게 나누고 점마다 변위와 값 하나 (von Mises 응력이나 온도)를 잰 표면.
"""
struct SurfaceField
    origin_m::NTuple{3, Float64}
    points::Vector{NTuple{3, Float64}}  # 형상의 좌표 (m)
    normals::Vector{NTuple{3, Float64}}
    vertex_face::Vector{UInt32}
    triangles::Vector{NTuple{3, UInt32}} # 꼭짓점 번호 (0부터)
    edges::Vector{NTuple{2, UInt32}}
    displacements_m::Vector{NTuple{3, Float64}}
    values::Vector{Float64}
end

grouped(values, count) = [ntuple(index -> values[start + index], count) for start in 0:count:(length(values) - count)]

"""
    surface_field(catalog, sample; limit=Inf, smallest_m=0.0, starts_at_zero=true, refinements=8, part_count=1) -> SurfaceField

면 목록 `catalog`의 표면을 나누며 `sample(point, normal)`로 `(변위, 값)`을 잰다. 잴 수 없으면 `nothing`이다. 먼저 고르게 나누고, 값이 급히 바뀌는 자리를 더 나눈다.
`limit`보다 큰 값은 같은 값으로 본다 (이론 응력이 무한대인 자리만 끝없이 나누지 않게). `smallest_m`보다 짧은 변은 값 때문에 나누지 않는다.
색 막대는 0에서 시작한다. `starts_at_zero=false`면 가장 작은 값에서 시작한다. `refinements`는 값 때문에 나누는 횟수의 한도다.
부품이 여럿이면 `part_count`에 부품의 수를 적는다. 부품마다의 삼각형과 꼭짓점의 한도를 그만큼 줄인다.
"""
function surface_field(catalog::NuriGeometry.FaceCatalog, sample; limit::Real=Inf, smallest_m::Real=0.0, starts_at_zero::Bool=true, refinements::Integer=8, part_count::Integer=1)
    mesh = surface_mesh(catalog)
    normals = [unit_vector(value[1:3]) for value in grouped(Float64.(mesh.normals), 4)]
    field = SurfaceField(mesh.origin_m, [point .+ mesh.origin_m for point in grouped(Float64.(mesh.positions), 3)], normals, copy(mesh.vertex_face),
                         grouped(mesh.triangles, 3), grouped(mesh.edges, 2), NTuple{3, Float64}[], Float64[])
    area_m2 = sum(face -> face.area_m2, catalog.faces)
    even_m = sqrt(4 / sqrt(3) * area_m2 * part_count / EVEN_FIELD_TRIANGLES)
    largest_count = LARGEST_FIELD_VERTICES / part_count
    edge_length(first, second) = sqrt(sum(abs2, field.points[first] .- field.points[second]))
    while length(field.points) < largest_count && split_edges!((first, second) -> edge_length(first, second) > even_m, field)
    end
    sample_new_points!(field, sample)
    refine_steep!(field, sample; limit=limit, smallest_m=smallest_m, starts_at_zero=starts_at_zero, refinements=refinements, largest_count=largest_count)
    move_with_nearest!(field)
    return field
end

# 이웃한 두 점의 값이 많이 다른 변을 나눈다.
function refine_steep!(field::SurfaceField, sample; limit::Real=Inf, smallest_m::Real, starts_at_zero::Bool, refinements::Integer=8, largest_count::Real=LARGEST_FIELD_VERTICES)
    edge_length(first, second) = sqrt(sum(abs2, field.points[first] .- field.points[second]))
    for turn in 1:refinements
        lowest, highest = value_range(field)
        span = min(highest, limit) - (starts_at_zero ? 0.0 : lowest)
        seen(vertex) = min(field.values[vertex], limit)
        is_steep(first, second) = edge_length(first, second) > smallest_m && abs(seen(first) - seen(second)) > FIELD_STEP * span
        if length(field.points) > largest_count || !split_edges!(is_steep, field)
            break
        end
        sample_new_points!(field, sample)
    end
end

function sample_again!(field::SurfaceField, sample)
    empty!(field.values)
    empty!(field.displacements_m)
    sample_new_points!(field, sample)
end

# 값을 재지 못한 점 (지운 작은 특징의 면)은 가장 가까운 점의 변위로 함께 움직이게 한다. 값은 NO_VALUE로 둔다.
function move_with_nearest!(field::SurfaceField)
    known = findall(!=(NO_VALUE), field.values)
    if isempty(known)
        return
    end
    for vertex in findall(==(NO_VALUE), field.values)
        nearest = argmin(other -> sum(abs2, field.points[other] .- field.points[vertex]), known)
        field.displacements_m[vertex] = field.displacements_m[nearest]
    end
end

# 잰 값의 가장 작은 값과 가장 큰 값.
function value_range(field::SurfaceField)
    known = Iterators.filter(!=(NO_VALUE), field.values)
    return isempty(known) ? (0.0, 0.0) : extrema(known)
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
    first_new = length(field.values) + 1
    resize!(field.values, length(field.points))
    resize!(field.displacements_m, length(field.points))
    Threads.@threads :greedy for vertex in first_new:length(field.points)
        found = sample(field.points[vertex], field.normals[vertex])
        field.displacements_m[vertex], field.values[vertex] = found === nothing ? ((0.0, 0.0, 0.0), NO_VALUE) : found
    end
end

# `name`은 값의 이름이다. 움직이지 않는 해석이면 변위를 뺀다.
function field_arrays(field::SurfaceField, name::AbstractString; moves::Bool=true)
    flat(values, type) = type[part for value in values for part in value]
    normals = Int8[part for value in field.normals for part in (round.(Int8, 127 .* value)..., Int8(0))]
    # Any로 두지 않으면 배열을 만들 때 모든 값이 한 가지 수 (Float32)로 바뀐다.
    arrays = Pair{String, Any}["positions" => flat((point .- field.origin_m for point in field.points), Float32), "normals" => normals, "vertex_face" => field.vertex_face,
            "triangles" => flat(field.triangles, UInt32), "edges" => flat(field.edges, UInt32),
            name => Float32.(field.values)]
    return moves ? push!(arrays, "displacement" => flat(field.displacements_m, Float32)) : arrays
end

# ---- 풀이 프로세스가 쓰는 쪽 ----

"""
    write_result_view(folder, case, result, object)

결과를 화면이 그릴 파일로 쓴다: `view/surface.bin`과 `view/surface.json`. 그릴 줄 모르는 결과면 아무것도 쓰지 않는다. `object`는 `result_record`의 값이다.
"""
write_result_view(folder, case, result, object) = nothing

function write_result_view(folder, case, result::NuriSolid3D.StaticResult, object)
    catalog = numbered_faces(case)
    if catalog === nothing
        return nothing
    end
    sampler = NuriSolid3D.SurfaceSampler(result.solution)
    limit_pa = only(entry["value"] for entry in object["quantities"] if entry["name"] == "max_von_mises")
    field = surface_field(catalog, (point, normal) -> NuriSolid3D.sample_surface(sampler, point, normal);
                          limit=limit_pa, smallest_m=NuriSolid3D.smallest_element_size(result.solution.problem.mesh) / 2)
    largest_m = maximum(value -> sqrt(sum(abs2, value)), field.displacements_m)
    shape = case_shape(case)
    is_plastic = result.solution.history !== nothing
    inner = inner_samples(shape, point -> stress_and_move(sampler, point; is_plastic=is_plastic), is_plastic ? 5 : 4)
    named_arrays = [field_arrays(field, "von_mises");
                    ["wall_distance" => vec(inner.distance_m), "von_mises_inside" => inner_part(inner, 1), "displacement_inside" => inner_part(inner, 2:4)]]
    shown = [("von_mises", "Pa", limit_pa), ("displacement", "m", largest_m), ("von_mises_inside", "Pa", limit_pa), ("displacement_inside", "m", largest_m)]
    if is_plastic
        largest_strain = only(entry["value"] for entry in object["quantities"] if entry["name"] == "max_plastic_strain")
        push!(named_arrays, "plastic_strain" => surface_strains(sampler, field), "plastic_strain_inside" => inner_part(inner, 5))
        push!(shown, ("plastic_strain", "", largest_strain), ("plastic_strain_inside", "", largest_strain))
    end
    return write_surface(folder, field, named_arrays, [record("name" => name, "unit" => unit, "lowest" => 0.0, "limit" => limit) for (name, unit, limit) in shown];
                         volume=volume_record(inner, shape))
end

# 표면의 점마다의 누적 소성 변형률.
function surface_strains(sampler, field::SurfaceField)
    strains = fill(Float32(NO_VALUE), length(field.points))
    Threads.@threads :greedy for vertex in eachindex(strains)
        found = NuriSolid3D.sample_yielding(sampler, field.points[vertex], field.normals[vertex])
        if found !== nothing
            strains[vertex] = found[3]
        end
    end
    return strains
end

# 부품 안의 한 자리의 응력과 변위. `is_plastic`이면 끝에 누적 소성 변형률을 붙인다. 재료가 없는 자리면 `nothing`이다.
function stress_and_move(sampler, point; is_plastic::Bool=false)
    found = NuriSolid3D.sample_yielding(sampler, point, (0.0, 0.0, 0.0))
    if found === nothing
        return nothing
    end
    return is_plastic ? (found[2], found[1]..., found[3]) : (found[2], found[1]...)
end

# 접촉 해석: 부품마다 표면과 안쪽의 응력과 변위, 접촉 압력을 재고 이어 붙인다. 맞닿은 두 면은 같은 자리에 있으므로 부품을 섞어서 재면 안 된다.
function write_result_view(folder, case, result::NuriSolid3D.ContactCaseResult, object)
    solution = result.solution
    catalogs = [try_boundary_faces(part.problem.mesh.shape) for part in solution.parts]
    if any(isnothing, catalogs)
        return nothing
    end
    amount(name) = only(entry["value"] for entry in object["quantities"] if entry["name"] == name)
    limit_pa, largest_m = amount("max_von_mises"), amount("max_displacement")
    shapes = [part.problem.mesh.shape for part in solution.parts]
    is_plastic = any(part_solution -> part_solution.history !== nothing, solution.solutions)
    fields, pressures_pa, strains, inners = SurfaceField[], Float64[], Float32[], InnerSamples[]
    for (number, (part, part_solution, catalog)) in enumerate(zip(solution.parts, solution.solutions, catalogs))
        sampler = NuriSolid3D.SurfaceSampler(part_solution)
        field = surface_field(catalog, (point, normal) -> NuriSolid3D.sample_surface(sampler, point, normal); limit=limit_pa,
                              smallest_m=NuriSolid3D.smallest_element_size(part.problem.mesh) / 2, part_count=length(catalogs))
        push!(fields, field)
        pressure_sampler = NuriSolid3D.ContactPressureSampler(solution, number)
        append!(pressures_pa, [shown_pressure(NuriSolid3D.contact_pressure_at(pressure_sampler, point, normal)) for (point, normal) in zip(field.points, field.normals)])
        push!(inners, inner_samples(shapes[number], point -> stress_and_move(sampler, point; is_plastic=is_plastic), is_plastic ? 5 : 4; largest_count=LARGEST_INNER_COUNT ÷ length(shapes)))
        if is_plastic
            append!(strains, surface_strains(sampler, field))
        end
    end
    field = joined_fields(fields, length.(getfield.(catalogs, :faces)))
    joined(part_of) = reduce(vcat, part_of.(inners))
    named_arrays = push!(field_arrays(field, "von_mises"), "contact_pressure" => Float32.(pressures_pa), "wall_distance" => joined(inner -> vec(inner.distance_m)),
                         "von_mises_inside" => joined(inner -> inner_part(inner, 1)), "displacement_inside" => joined(inner -> inner_part(inner, 2:4)))
    shown = [("von_mises", "Pa", limit_pa), ("displacement", "m", largest_m), ("contact_pressure", "Pa", max(maximum(pressures_pa), 0.0)),
             ("von_mises_inside", "Pa", limit_pa), ("displacement_inside", "m", largest_m)]
    if is_plastic
        largest_strain = maximum(stress -> stress.plastic_strain, result.stresses)
        push!(named_arrays, "plastic_strain" => strains, "plastic_strain_inside" => joined(inner -> inner_part(inner, 5)))
        push!(shown, ("plastic_strain", "", largest_strain), ("plastic_strain_inside", "", largest_strain))
    end
    return write_surface(folder, field, named_arrays, [record("name" => name, "unit" => unit, "lowest" => 0.0, "limit" => limit) for (name, unit, limit) in shown];
                         volume=volume_record(inners, shapes))
end

# 당겨지는 자리 (붙임)의 압력은 0으로, 다른 부품과 이어지지 않은 자리는 값이 없는 것으로 그린다.
shown_pressure(value) = value === nothing ? NO_VALUE : max(value, 0.0)

try_boundary_faces(shape) = NuriSolid3D.try_boundary_faces(shape)

# 부품마다의 표면을 하나로 잇는다. 면 번호는 앞 부품들의 면의 수만큼 민다 (조립품 전체의 면 번호와 같다).
function joined_fields(fields::Vector{SurfaceField}, face_counts)
    join(name) = reduce(vcat, [getfield(field, name) for field in fields])
    first_vertex = UInt32.(cumsum([0; length.(getfield.(fields, :points))[1:(end - 1)]]))
    first_face = UInt32.(cumsum([0; face_counts[1:(end - 1)]]))
    moved(name) = reduce(vcat, [[corners .+ shift for corners in getfield(field, name)] for (field, shift) in zip(fields, first_vertex)])
    faces = reduce(vcat, [field.vertex_face .+ shift for (field, shift) in zip(fields, first_face)])
    points = join(:points)
    lower, upper = [ntuple(axis -> bound(point -> point[axis], points), 3) for bound in (minimum, maximum)]
    return SurfaceField((lower .+ upper) ./ 2, points, join(:normals), faces, moved(:triangles), moved(:edges), join(:displacements_m), join(:values))
end

# 비정상 해석의 안쪽 표본에 담을 수의 한도. 시각이 많으면 표본의 간격을 키운다.
const LARGEST_INNER_VALUES = 3_000_000

# 비정상이면 남긴 시각의 온도를 모두 쓴다. `temperature`와 `temperature_inside`는 끝 시각의 온도이고,
# `temperature_times`와 `temperature_inside_times`는 시각마다의 온도를 차례로 이은 것이다 (`times_s`).
# 부품이 여럿이면 부품마다 재서 잇는다. 접촉 열저항이 있으면 맞닿은 두 면의 온도가 다르므로 부품을 섞어서 재면 안 된다.
function write_result_view(folder, case, result::NuriHeat3D.Heat3DCaseResult, object)
    is_assembly = result.problem isa NuriHeat3D.HeatAssembly
    shapes = is_assembly ? [problem.shape for problem in result.problem.problems] : [case_shape(case)]
    catalogs = try_boundary_faces.(shapes)
    if any(isnothing, catalogs)
        return nothing
    end
    transient = result.transient
    frames = transient === nothing ? [result.temperature_K] : transient.temperatures_K
    spaces = is_assembly ? result.space.parts : [result.space]
    frames_of(number) = is_assembly ? [view(temperature_K, NuriHeat3D.part_nodes(result.space, number)) for temperature_K in frames] : frames
    found = [part_temperatures(shapes[number], catalogs[number], spaces[number], frames_of(number), length(shapes)) for number in eachindex(shapes)]
    field = joined_fields(getfield.(found, :field), length.(getfield.(catalogs, :faces)))
    surface_K, inners = reduce(vcat, getfield.(found, :surface_K)), getfield.(found, :inner)
    distances_m = reduce(vcat, [vec(inner.distance_m) for inner in inners])
    inner_K = [reduce(vcat, [inner_part(inner, number) for inner in inners]) for number in eachindex(frames)]
    lowest_K, highest_K = extrema(Iterators.filter(!=(Float32(NO_VALUE)), surface_K); init=(Inf, -Inf))
    # 부품 안에서 열이 나면 안쪽이 표면보다 뜨겁다.
    is_inside = distances_m .<= 0
    inner_lowest_K = minimum(values -> minimum(values[is_inside]; init=lowest_K), inner_K)
    inner_highest_K = maximum(values -> maximum(values[is_inside]; init=highest_K), inner_K)
    named_arrays = [field_arrays(field, "temperature"; moves=false); ["wall_distance" => distances_m, "temperature_inside" => inner_K[end]]]
    if transient !== nothing
        push!(named_arrays, "temperature_times" => vec(surface_K), "temperature_inside_times" => reduce(vcat, inner_K))
    end
    return write_surface(folder, field, named_arrays,
                         [record("name" => "temperature", "unit" => "K", "lowest" => lowest_K, "limit" => highest_K),
                          record("name" => "temperature_inside", "unit" => "K", "lowest" => inner_lowest_K, "limit" => inner_highest_K)];
                         volume=is_assembly ? volume_record(inners, shapes) : volume_record(only(inners), only(shapes)), times_s=transient === nothing ? nothing : transient.times_s)
end

# 부품 하나의 표면, 표면의 점과 안쪽 표본의 시각마다의 온도. `part_count`는 부품의 수다.
function part_temperatures(shape, catalog, space, frames, part_count)
    sample_frame(temperature_K) = function (point, normal)
        value_K = NuriHeat3D.surface_temperature(space, temperature_K, point)
        return value_K === nothing ? nothing : ((0.0, 0.0, 0.0), value_K)
    end
    smallest_m = space.tree.root_size_m / 2^space.finest_level / 2
    # 갑자기 뜨거워진 면 옆은 처음에 온도가 가장 급히 바뀐다. 처음과 끝에 모두 맞게 나눈다.
    field = surface_field(catalog, sample_frame(frames[min(2, end)]); smallest_m=smallest_m, starts_at_zero=false, part_count=part_count)
    if length(frames) > 1
        sample_again!(field, sample_frame(frames[end]))
        refine_steep!(field, sample_frame(frames[end]); smallest_m=smallest_m, starts_at_zero=false, largest_count=LARGEST_FIELD_VERTICES / part_count)
    end
    inner = inner_samples(shape, point -> NuriHeat3D.surface_temperatures(space, frames, point), length(frames);
                          largest_count=min(LARGEST_INNER_COUNT, LARGEST_INNER_VALUES ÷ length(frames)) ÷ part_count)
    return (field=field, surface_K=surface_frames(field, space, frames), inner=inner)
end

# 표면의 점마다, 시각마다의 온도 (K). 열 하나가 시각 하나다.
function surface_frames(field::SurfaceField, space, frames)
    found_K = fill(Float32(NO_VALUE), length(field.points), length(frames))
    Threads.@threads :greedy for vertex in eachindex(field.points)
        values_K = NuriHeat3D.surface_temperatures(space, frames, field.points[vertex])
        if values_K !== nothing
            found_K[vertex, :] .= values_K
        end
    end
    return found_K
end

# 모드마다 움직임을 `mode_1`, `mode_2`, …로 쓴다. 움직임의 크기에는 뜻이 없으므로 표면에서 가장 큰 곳을 1로 맞춘다. 조립품이면 모든 부품에서 가장 큰 곳이다.
function write_result_view(folder, case, result::NuriSolid3D.ModalCaseResult, object)
    modal = result.modal
    is_assembly = isa(modal.problem, NuriSolid3D.SolidAssembly)
    parts = is_assembly ? [NuriSolid3D.part_modes(modal, number) for number in eachindex(modal.problem.parts)] : [modal]
    catalogs = is_assembly ? [try_boundary_faces(part.problem.mesh.shape) for part in parts] : [numbered_faces(case)]
    if any(isnothing, catalogs) || isempty(modal.frequencies_hz)
        return nothing
    end
    views = [mode_part_view(part, catalog, length(parts)) for (part, catalog) in zip(parts, catalogs)]
    field = is_assembly ? joined_fields([view.field for view in views], length.(getfield.(catalogs, :faces))) : views[1].field
    named_arrays = filter(entry -> entry.first ∉ ("von_mises", "displacement"), field_arrays(field, "von_mises"))
    for mode in eachindex(modal.frequencies_hz)
        moves = reduce(vcat, [view.moves[mode] for view in views])
        largest = maximum(value -> sqrt(sum(abs2, value)), moves)
        push!(named_arrays, "mode_$(mode)" => Float32[part / largest for value in moves for part in value])
    end
    return write_surface(folder, field, named_arrays,
                         [record("name" => "mode_$(mode)", "unit" => "", "lowest" => 0.0, "limit" => 1.0) for mode in eachindex(modal.frequencies_hz)])
end

# 부품 하나의 표면과, 모드마다 표면의 점이 움직이는 벡터. 진동 모양은 완만하므로 표면을 고르게만 나눈다.
function mode_part_view(modal, catalog, part_count)
    samplers = NuriSolid3D.mode_samplers(modal)
    sample_with(sampler) = (point, normal) -> NuriSolid3D.sample_surface(sampler, point, normal)
    field = surface_field(catalog, sample_with(samplers[1]); refinements=0, part_count=part_count)
    moves = [copy(field.displacements_m)]
    for sampler in samplers[2:end]
        sample_again!(field, sample_with(sampler))
        move_with_nearest!(field)
        push!(moves, copy(field.displacements_m))
    end
    return (field=field, moves=moves)
end

# 흔들리는 하중의 응답에서 3D에 그릴 응력 하나: 이름, 색 막대의 끝, 가장 큰 진동수, 한 자리의 (변위, 응력)을 재는 함수.
struct ShownStress{F}
    name::String
    limit_pa::Float64
    frequency_hz::Float64
    sample::F
end

# 3D에 그릴 응력마다의 이름, 색 막대의 끝, 진동수. 일정한 하중이 함께 있으면 둘을 합친 응력이 뒤에 온다.
# 부품이 여럿이면 응력이 가장 큰 부품의 값이다.
function shown_limits(result::NuriSolid3D.HarmonicCaseResult)
    limit_pa, _, frequency_hz = judged_vibration_stress(result)
    checks = result.stress_check === nothing ? [part.check for part in result.parts] : [result.stress_check]
    pairs = [check.combined.highest for check in checks if check.combined !== nothing]
    if isempty(pairs)
        return [("von_mises", limit_pa, frequency_hz)]
    end
    highest = argmax(pair -> pair.stress.total_pa, pairs)
    return [("von_mises", limit_pa, frequency_hz), ("combined_von_mises", highest.stress.total_pa, highest.frequency_hz)]
end

# `response`는 부품 하나의 응답, `whole`은 조립품 전체의 응답이다 (부품이 하나면 같다).
function shown_stresses(response, whole, limits, sampler)
    return map(limits) do (name, limit_pa, frequency_hz)
        sample = name == "von_mises" ? NuriSolid3D.sample_vibration : sample_total
        return ShownStress(name, limit_pa, frequency_hz, motion_sampler(sample, response, whole, sampler, frequency_hz))
    end
end

function sample_total(inputs...)
    found = NuriSolid3D.sample_loaded_vibration(inputs...)
    return found === nothing ? nothing : (found[1], found[2].total_pa)
end

# 진동수 하나의 변위와 응력을 재는 함수. 복소 변위를 전체가 가장 멀리 간 순간의 변위로 바꾼다.
function motion_sampler(sample, response, whole, sampler, frequency_hz)
    u = NuriSolid3D.vibration_at(response, frequency_hz)
    _, place = NuriSolid3D.largest_physical_displacement(whole.modal.problem, NuriSolid3D.vibration_at(whole, frequency_hz))
    turn = farthest_turn(NuriSolid3D.vibration_at(whole, frequency_hz, place))
    return function (point, normal)
        found = sample(response, sampler, u, point, normal)
        return found === nothing ? nothing : (real.(found[1] .* turn), found[2])
    end
end

# 변위는 변위가 가장 큰 진동수에서, 응력은 응력마다 가장 큰 진동수에서 쓴다 (`frequency_Hz`).
function write_result_view(folder, case, result::NuriSolid3D.HarmonicCaseResult, object)
    whole = result.response
    responses = isempty(result.parts) ? [whole] : [part.response for part in result.parts]
    shapes = isempty(result.parts) ? [case_shape(case)] : [response.modal.problem.mesh.shape for response in responses]
    catalogs = isempty(result.parts) ? [numbered_faces(case)] : try_boundary_faces.(shapes)
    if any(isnothing, catalogs)
        return nothing
    end
    limits, motion_hz = shown_limits(result), result.peak_frequency_hz
    views = [harmonic_part_view(response, whole, limits, motion_hz, catalog, shape, length(shapes)) for (response, catalog, shape) in zip(responses, catalogs, shapes)]
    field = length(views) == 1 ? views[1].field : joined_fields([view.field for view in views], length.(getfield.(catalogs, :faces)))
    named_arrays = filter!(entry -> entry.first != "von_mises", field_arrays(field, "von_mises"))
    append!(named_arrays, [name => reduce(vcat, [view.arrays[position].second for view in views]) for (position, (name, _)) in enumerate(views[1].arrays)])
    inners = [view.inner for view in views]
    shown = [[(name, "Pa", limit_pa, frequency_hz) for (name, limit_pa, frequency_hz) in limits]; ("displacement", "m", result.peak_displacement_m, motion_hz)]
    return write_surface(folder, field, named_arrays,
                         [record("name" => name * ending, "unit" => unit, "lowest" => 0.0, "limit" => limit, "frequency_Hz" => frequency_hz)
                          for ending in ("", "_inside") for (name, unit, limit, frequency_hz) in shown];
                         volume=length(views) == 1 ? volume_record(inners[1], shapes[1]) : volume_record(inners, shapes))
end

# 부품 하나의 표면 (변위가 가장 큰 진동수의 변위를 담음), 응력과 안쪽 값의 배열, 안쪽의 표본.
function harmonic_part_view(response, whole, limits, motion_hz, catalog, shape, part_count)
    sampler = NuriSolid3D.vibration_sampler(response)
    stresses = shown_stresses(response, whole, limits, sampler)
    sample_motion = motion_sampler(NuriSolid3D.sample_vibration, response, whole, sampler, motion_hz)
    smallest_m = NuriSolid3D.smallest_element_size(response.modal.problem.mesh) / 2
    field = surface_field(catalog, stresses[1].sample; limit=stresses[1].limit_pa, smallest_m=smallest_m, part_count=part_count)
    # 응력마다 급히 바뀌는 자리가 다르므로, 표면을 응력마다 더 나눈 뒤에 값을 쓴다.
    for stress in stresses[2:end]
        sample_again!(field, stress.sample)
        refine_steep!(field, stress.sample; limit=stress.limit_pa, smallest_m=smallest_m, starts_at_zero=true)
    end
    arrays = Pair{String, Vector{Float32}}[]
    for stress in stresses
        sample_again!(field, stress.sample)
        move_with_nearest!(field)
        push!(arrays, stress.name => Float32.(field.values))
        if stress.frequency_hz != motion_hz
            push!(arrays, "$(stress.name)_motion" => Float32[part for value in field.displacements_m for part in value])
        end
    end
    sample_again!(field, sample_motion)
    move_with_nearest!(field)
    none = (0.0, 0.0, 0.0)
    inner = inner_samples(shape, function (point)
        motion, found = sample_motion(point, none), [stress.sample(point, none) for stress in stresses]
        return motion === nothing || any(isnothing, found) ? nothing : (motion[1]..., last.(found)...)
    end, 3 + length(stresses); largest_count=LARGEST_INNER_COUNT ÷ part_count)
    push!(arrays, "wall_distance" => vec(inner.distance_m), "displacement_inside" => inner_part(inner, 1:3))
    append!(arrays, ["$(stress.name)_inside" => inner_part(inner, 3 + position) for (position, stress) in enumerate(stresses)])
    return (field=field, arrays=arrays, inner=inner)
end

# 복소 변위 d가 가장 멀리 가는 순간의 e^{iθ}. |Re(d e^{iθ})|² = (Σ|d|² + Re(e^{2iθ} Σd²)) / 2라서 e^{2iθ}가 Σd²의 켤레와 나란할 때 가장 크다.
farthest_turn(displacement) = cis(-angle(sum(value -> value^2, displacement)) / 2)

# 불규칙한 진동의 응답에서 3D에 그릴 값: 이름, 한 자리의 (변위, RandomStress, 여섯 응력, 1σ 변위)에서 읽는 함수.
const RANDOM_FIELDS = [("peak_von_mises", sample -> NuriSolid3D.peak_stress(sample[2])), ("rms_von_mises", sample -> NuriSolid3D.rms_stress(sample[2])),
                       ("rms_displacement", sample -> sample[4])]

# 표면의 움직임은 가장 크게 흔들리는 모양이다. 실제로는 여러 모양이 섞여 불규칙하게 움직인다.
# 부품이 여럿이면 부품마다 재서 잇는다. 색 막대의 끝은 모든 부품의 최대다.
function write_result_view(folder, case, result::NuriSolid3D.RandomCaseResult, object)
    whole, is_single = result.response, isempty(result.parts)
    responses = is_single ? [whole] : [part.response for part in result.parts]
    shapes = is_single ? [case_shape(case)] : [NuriSolid3D.solved_problem(response).mesh.shape for response in responses]
    catalogs = is_single ? [numbered_faces(case)] : try_boundary_faces.(shapes)
    if any(isnothing, catalogs)
        return nothing
    end
    peak, highest = highest_places(result)
    limits = (NuriSolid3D.peak_stress(peak.stress), NuriSolid3D.rms_stress(highest.stress), result.displacement_rms_m)
    motion = NuriSolid3D.main_motion(whole)
    views = map(responses, NuriSolid3D.part_dof_ranges(NuriSolid3D.solved_problem(whole)), catalogs) do response, range, catalog
        return random_part_view(response, NuriSolid3D.random_sampler(response, motion[range]), limits, catalog, length(responses))
    end
    field = is_single ? views[1].field : joined_fields([view.field for view in views], length.(getfield.(catalogs, :faces)))
    named_arrays = filter!(entry -> entry.first != "von_mises", field_arrays(field, "von_mises"))
    append!(named_arrays, [name => reduce(vcat, [view.arrays[position].second for view in views]) for (position, (name, _)) in enumerate(views[1].arrays)])
    inners = [view.inner for view in views]
    return write_surface(folder, field, named_arrays,
                         [record("name" => name * ending, "unit" => name == "rms_displacement" ? "m" : "Pa", "lowest" => 0.0, "limit" => limit, "is_swinging" => isempty(ending))
                          for ending in ("", "_inside") for ((name, _), limit) in zip(RANDOM_FIELDS, limits)];
                         volume=is_single ? volume_record(inners[1], shapes[1]) : volume_record(inners, shapes))
end

# 부품 하나의 표면, 값마다의 배열, 안쪽의 표본.
function random_part_view(response, sampler, limits, catalog, part_count)
    none = (0.0, 0.0, 0.0)
    function sampling(value_of)
        return function (point, normal)
            found = NuriSolid3D.sample_random_stress(response, sampler, point, normal)
            return found === nothing ? nothing : (found[1], value_of(found))
        end
    end
    mesh = NuriSolid3D.solved_problem(response).mesh
    smallest_m = NuriSolid3D.smallest_element_size(mesh) / 2
    field = surface_field(catalog, sampling(RANDOM_FIELDS[1][2]); limit=limits[1], smallest_m=smallest_m, part_count=part_count)
    # 값마다 급히 바뀌는 자리가 다르므로, 표면을 값마다 더 나눈 뒤에 값을 쓴다.
    for ((name, value_of), limit) in zip(RANDOM_FIELDS[2:end], limits[2:end])
        sample_again!(field, sampling(value_of))
        refine_steep!(field, sampling(value_of); limit=limit, smallest_m=smallest_m, starts_at_zero=true)
    end
    arrays = Pair{String, Vector{Float32}}[]
    for (name, value_of) in RANDOM_FIELDS
        sample_again!(field, sampling(value_of))
        move_with_nearest!(field)
        push!(arrays, name => Float32.(field.values))
    end
    inner = inner_samples(mesh.shape, function (point)
        found = NuriSolid3D.sample_random_stress(response, sampler, point, none)
        return found === nothing ? nothing : Tuple(value_of(found) for (_, value_of) in RANDOM_FIELDS)
    end, length(RANDOM_FIELDS); largest_count=LARGEST_INNER_COUNT ÷ part_count)
    push!(arrays, "wall_distance" => vec(inner.distance_m))
    append!(arrays, ["$(name)_inside" => inner_part(inner, position) for (position, (name, _)) in enumerate(RANDOM_FIELDS)])
    return (field=field, arrays=arrays, inner=inner)
end

# 내부 유동: 벽의 압력과, 유체 안을 고른 간격으로 잰 3D 표본 (`volume`). 시간에 따라 변하면 남긴 시각마다 잰다. 화면이 표본을 잘라 단면의 속도와 압력을 그린다.
function write_result_view(folder, case, result::NuriFlow3D.FlowCaseResult, object)
    simulation = result.simulation
    if !isa(simulation, NuriFlow3D.AbstractInternalFlow)
        return nothing
    end
    catalog = numbered_faces(case)
    if catalog === nothing
        return nothing
    end
    history = result.history
    field = surface_field(catalog, (point, normal) -> ((0.0, 0.0, 0.0), NuriFlow3D.nearest_pressure(simulation, point));
                          smallest_m=NuriFlow3D.smallest_cell_size(simulation) / 2, starts_at_zero=false, refinements=history === nothing ? 2 : 1) # 시각마다 값을 쓰므로 점을 줄인다.
    volume = NuriFlow3D.fluid_volume(simulation, history)
    is_transient = history !== nothing
    wall_pa = is_transient ? NuriFlow3D.wall_pressures(simulation, history, field.points) : reshape(copy(field.values), :, 1)
    lowest_pa, highest_pa = extrema(wall_pa)
    is_inside = volume.wall_distance_m .<= 0
    inside_pa = [values[is_inside] for values in eachslice(volume.pressure_pa; dims=4)]
    fastest_m_s = only(entry["value"] for entry in object["quantities"] if entry["name"] == "max_speed")
    # 배열은 Float32다. 압력이 높고 압력 차이가 작으면 차이가 사라지므로, 압력은 가장 낮은 벽의 압력을 빼고 쓴다 (`base`).
    field.values .= wall_pa[:, end] .- lowest_pa
    speeds, pressures = reshape(volume.speed_m_s, :, length(volume.times_s)), reshape(Float32.(volume.pressure_pa .- lowest_pa), :, length(volume.times_s))
    named_arrays = [field_arrays(field, "wall_pressure"; moves=false);
                    ["wall_distance" => vec(volume.wall_distance_m), "speed" => speeds[:, end], "pressure" => pressures[:, end]]]
    # 비정상이면 남긴 시각의 값을 차례로 잇는다. 이름의 뜻은 열전도와 같다.
    if is_transient
        push!(named_arrays, "speed_times" => vec(speeds), "pressure_times" => vec(pressures), "wall_pressure_times" => vec(Float32.(wall_pa .- lowest_pa)))
    end
    fields = [record("name" => "speed", "unit" => "m/s", "lowest" => 0.0, "limit" => fastest_m_s),
              record("name" => "pressure", "unit" => "Pa", "lowest" => minimum(values -> minimum(values; init=lowest_pa), inside_pa),
                     "limit" => maximum(values -> maximum(values; init=highest_pa), inside_pa), "base" => lowest_pa),
              record("name" => "wall_pressure", "unit" => "Pa", "lowest" => lowest_pa, "limit" => highest_pa, "base" => lowest_pa)]
    axis, place_m = first_section(simulation)
    return write_surface(folder, field, named_arrays, fields; times_s=is_transient ? volume.times_s : nothing,
                         volume=record("lower_m" => volume.lower_m, "spacing_m" => volume.spacing_m, "counts" => volume.counts, "axis" => axis, "place_m" => place_m))
end

# 처음에 보일 단면: 포트의 가운데가 가장 덜 흩어진 축에 수직이고, 첫 포트의 가운데를 지난다. 흩어진 크기가 같으면 형상이 얇은 쪽을 고른다.
function first_section(simulation)
    box = NuriGeometry.bounding_box(simulation.region.shape)
    centers = [port.center for port in simulation.region.ports]
    if isempty(centers)
        centers = [(box.lo .+ box.hi) ./ 2]
    end
    spread(axis) = maximum(center -> center[axis], centers) - minimum(center -> center[axis], centers)
    longest_m = maximum(box.hi .- box.lo)
    axis = argmin(axis -> (round(spread(axis) / longest_m; digits=6), box.hi[axis] - box.lo[axis]), 1:3)
    return axis, centers[1][axis]
end

case_shape(case) = NuriGeometry.shape_from_table(case.params["geometry"])

# 형상의 면 목록. 기본 도형 (상자, 원기둥)에는 면 번호가 없어서 `nothing`이다.
function numbered_faces(case)
    try
        return NuriGeometry.boundary_faces(case_shape(case))
    catch exception
        exception isa ArgumentError ? (return nothing) : rethrow()
    end
end

# `fields`는 그릴 값의 이름, 단위, 색 막대의 두 끝이다. `base`가 있으면 배열의 값에 더해야 실제 값이다. `volume`은 3D 표본의 자리다 (진동 모양에는 없다. 접촉 해석에는 부품마다의 격자가 `grids`에 있다). `times_s`는 시간에 따라 변하는 값의 시각이다.
function write_surface(folder, field::SurfaceField, named_arrays, fields; volume=nothing, times_s=nothing)
    bytes, arrays = array_bytes(named_arrays)
    write_whole(joinpath(folder, "view", "surface.bin"), bytes)
    write_whole(joinpath(folder, "view", "surface.json"),
                json_text(record("origin_m" => field.origin_m, "arrays" => arrays, "vertex_count" => length(field.points),
                                 "triangle_count" => length(field.triangles), "fields" => fields, "volume" => volume, "times_s" => times_s)))
    return nothing
end

# ---- 조작 ----

function result_field(project::Project, input)
    folder = run_folder(project, input["run_id"])
    description = joinpath(folder, "view", "surface.json")
    if !isfile(description)
        throw(OperationError("no_result", "이 실행에는 화면에 그릴 표면의 값이 없습니다"; where="run_id",
                             hint="끝난 구조 해석 (solid3d_static), 접촉 해석 (solid3d_contact), 고유 진동 (solid3d_modal), 흔들리는 하중의 응답 (solid3d_harmonic), 불규칙한 진동 (solid3d_random), 열전도 (heat3d_steady, heat3d_transient), 내부 유동 (flow3d)에만 있습니다. 숫자는 result_read로 보십시오."))
    end
    stored = read_record_file(description)
    return record("run_id" => input["run_id"], "data_file" => shown_path(project, joinpath(folder, "view", "surface.bin")),
                  (name => stored[name] for name in ("origin_m", "arrays", "vertex_count", "triangle_count", "fields"))...,
                  "volume" => get(stored, "volume", nothing), "times_s" => get(stored, "times_s", nothing))
end
