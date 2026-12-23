# STEP 부품이 얇은 판으로 되어 있는지 보고, 셸 격자를 만들 한쪽 면과 판 두께를 찾는다.
# 방법: 면마다 여러 점에서 안쪽으로 곧게 선을 쏘아 맞은편 면까지의 거리 (두께)를 잰다.

"""
    ThinWall

얇은 판 부품을 셸로 바꾸는 정보다. 셸의 가운데 면은 `skin` 면을 안쪽으로 t/2만큼 옮긴 것이다.

- `skin`: 격자를 만들 면의 번호. 판의 한쪽만 들어 있다.
- `thickness_m`: 면 번호마다 판 두께 t (m). 판이 아닌 면은 `Inf`다.
- `wall_fraction`: 전체 넓이 가운데 판의 넓은 면이 차지하는 비율.
"""
struct ThinWall
    skin::Vector{Int}
    thickness_m::Vector{Float64}
    wall_fraction::Float64
end

# 점 origin에서 단위 방향 direction으로 쏜 선이 처음 만나는 삼각형: (거리, 삼각형 번호). 없으면 (Inf, 0).
# Möller-Trumbore 방법: x = a + b₁ (b − a) + b₂ (c − a)의 b₁, b₂ ≥ 0, b₁ + b₂ ≤ 1을 찾는다.
function first_hit(catalog::FaceCatalog, origin::Point3, direction::Point3, smallest_distance_m::Real)
    nearest_m = Inf
    nearest_triangle = 0
    margin = 1e-9
    for (index, triangle) in enumerate(catalog.triangles)
        a = catalog.vertices[triangle[1]]
        first_edge = sub3(catalog.vertices[triangle[2]], a)
        second_edge = sub3(catalog.vertices[triangle[3]], a)
        pivot = cross3(direction, second_edge)
        determinant = dot3(first_edge, pivot)
        if abs(determinant) < 1e-14 * norm3(first_edge) * norm3(second_edge)
            continue
        end
        from_corner = sub3(origin, a)
        first_weight = dot3(from_corner, pivot) / determinant
        if first_weight < -margin || first_weight > 1 + margin
            continue
        end
        turned = cross3(from_corner, first_edge)
        second_weight = dot3(direction, turned) / determinant
        if second_weight < -margin || first_weight + second_weight > 1 + margin
            continue
        end
        distance_m = dot3(second_edge, turned) / determinant
        if distance_m > smallest_distance_m && distance_m < nearest_m
            nearest_m = distance_m
            nearest_triangle = index
        end
    end
    return nearest_m, nearest_triangle
end

function triangle_normal_area(catalog::FaceCatalog, index::Integer)
    a, b, c = map(vertex -> catalog.vertices[vertex], catalog.triangles[index])
    doubled = cross3(sub3(b, a), sub3(c, a))
    size_m2 = norm3(doubled)
    return size_m2 > 0 ? scale3(doubled, 1 / size_m2) : (0.0, 0.0, 0.0), size_m2 / 2
end

# 삼각형 안의 점들 (무게중심 좌표). 큰 삼각형이 두 개뿐인 평면에서도 여러 자리를 본다.
const SAMPLE_WEIGHTS = ((1 / 3, 1 / 3), (0.6, 0.2), (0.2, 0.6), (0.2, 0.2), (0.86, 0.07), (0.07, 0.86), (0.07, 0.07),
                        (0.45, 0.45), (0.1, 0.45), (0.45, 0.1))
const SAMPLED_TRIANGLES_PER_FACE = 12

# 면마다 잰 두께의 중앙값과, 표본의 90 % 안에서 두께가 고른지, 맞은편 면의 번호를 구한다.
function face_thickness(catalog::FaceCatalog)
    face_total = length(catalog.faces)
    thickness_m = fill(Inf, face_total)
    spread = fill(Inf, face_total)
    opposite = [Set{Int}() for _ in 1:face_total]
    members = [Int[] for _ in 1:face_total]
    for (index, face) in enumerate(catalog.triangle_face)
        push!(members[face], index)
    end
    box = bounding_box(catalog.shape)
    tolerance_m = 1e-6 * norm3(box_extent(box))
    for face in 1:face_total
        largest_first = sort(members[face]; by=index -> -last(triangle_normal_area(catalog, index)))
        distances = Float64[]
        hits = Int[]
        for index in first(largest_first, SAMPLED_TRIANGLES_PER_FACE)
            normal, area_m2 = triangle_normal_area(catalog, index)
            if area_m2 == 0
                continue
            end
            a, b, c = map(vertex -> catalog.vertices[vertex], catalog.triangles[index])
            for (second, third) in SAMPLE_WEIGHTS
                point = add3(add3(scale3(a, 1 - second - third), scale3(b, second)), scale3(c, third))
                distance_m, hit = first_hit(catalog, point, scale3(normal, -1.0), tolerance_m)
                # 맞은편 면이 거의 나란할 때만 판의 두께로 센다.
                if hit > 0 && dot3(first(triangle_normal_area(catalog, hit)), normal) < -0.8
                    push!(distances, distance_m)
                    push!(hits, catalog.triangle_face[hit])
                else
                    push!(distances, Inf)
                end
            end
        end
        if isempty(distances)
            continue
        end
        sort!(distances)
        thickness_m[face] = distances[cld(length(distances), 2)]
        low = distances[max(1, floor(Int, 0.05 * length(distances)))]
        high = distances[ceil(Int, 0.95 * length(distances))]
        spread[face] = isfinite(high) ? (high - low) / thickness_m[face] : Inf
        for hit in hits
            if count(==(hit), hits) > 0.02 * length(hits)
                push!(opposite[face], hit)
            end
        end
    end
    return thickness_m, spread, opposite
end

# 면의 대표 폭 (m): 넓이 / 가장 긴 변
function face_width(catalog::FaceCatalog, face::Integer)
    lo = fill(Inf, 3)
    hi = fill(-Inf, 3)
    for (index, triangle) in enumerate(catalog.triangles)
        if catalog.triangle_face[index] == face
            for vertex in triangle, axis in 1:3
                lo[axis] = min(lo[axis], catalog.vertices[vertex][axis])
                hi[axis] = max(hi[axis], catalog.vertices[vertex][axis])
            end
        end
    end
    return catalog.faces[face].area_m2 / maximum(hi - lo)
end

# 판의 넓은 면들을 모서리로 이어진 묶음으로 나눈다. 모서리의 양 끝 꼭짓점이 같은 자리에 있으면 이어진 것이다.
function connected_wall_groups(catalog::FaceCatalog, is_wall)
    scale_m = norm3(box_extent(bounding_box(catalog.shape)))
    key(vertex) = map(x -> round(Int, x / (1e-7 * scale_m)), catalog.vertices[vertex])
    edge_faces = Dict{Any, Vector{Int}}()
    for (index, triangle) in enumerate(catalog.triangles)
        face = catalog.triangle_face[index]
        for (from, to) in ((1, 2), (2, 3), (3, 1))
            ends = minmax(key(triangle[from]), key(triangle[to]))
            push!(get!(edge_faces, ends, Int[]), face)
        end
    end
    neighbors = [Set{Int}() for _ in catalog.faces]
    for faces in values(edge_faces), first_face in faces, second_face in faces
        if first_face != second_face && is_wall[first_face] && is_wall[second_face]
            push!(neighbors[first_face], second_face)
        end
    end
    group = zeros(Int, length(catalog.faces))
    group_total = 0
    for start in eachindex(catalog.faces)
        if is_wall[start] && group[start] == 0
            group_total += 1
            waiting = [start]
            group[start] = group_total
            while !isempty(waiting)
                for next_face in neighbors[pop!(waiting)]
                    if group[next_face] == 0
                        group[next_face] = group_total
                        push!(waiting, next_face)
                    end
                end
            end
        end
    end
    return group, group_total
end

"""
    find_thin_wall(catalog) -> (wall, reason)

얇은 판 부품이면 `ThinWall`을, 아니면 `nothing`을 돌려준다. `reason`은 판단의 이유다.

1. 면마다 안쪽으로 두께를 잰다. t ≤ 폭/4 (원통 면은 t ≤ 반지름/4)이고 고르면 (변화 10 % 안) 판의 넓은 면이다.
   굽힘처럼 좁은 면은 두께가 이미 찾은 판 두께의 1.3배 안이면 넣는다.
2. 넓은 면이 전체 넓이의 80 %보다 적으면 두꺼운 부품이다.
3. 넓은 면을 이어진 묶음으로 나누고, 서로 맞은편인 묶음 가운데 넓은 쪽만 고른다.
   한 묶음이 자기 자신과 마주 보거나, 고른 면의 Σ A t가 부피 V보다 7 % 넘게 작으면 (T자로 만나는 판) 셸로 만들지 않는다.
"""
function find_thin_wall(catalog::FaceCatalog)
    thickness_m, spread, opposite = face_thickness(catalog)
    area_m2 = [face.area_m2 for face in catalog.faces]
    # 원통 면은 반지름도 폭으로 본다. 반지름에 견주어 두꺼운 관은 셸로 풀 수 없다.
    widths_m = [min(face_width(catalog, face), something(catalog.faces[face].radius_m, Inf)) for face in eachindex(area_m2)]
    is_wall = [spread[face] <= 0.1 && thickness_m[face] <= widths_m[face] / 4 for face in eachindex(area_m2)]
    if any(is_wall)
        largest_wall_m = maximum(thickness_m[is_wall])
        for face in eachindex(area_m2)
            if !is_wall[face] && spread[face] <= 0.1 && thickness_m[face] <= 1.3 * largest_wall_m
                is_wall[face] = !isempty(opposite[face])
            end
        end
    end
    wall_fraction = sum(area_m2[is_wall]) / sum(area_m2)
    fraction_text = "판의 넓은 면이 전체 넓이의 $(round(Int, 100 * wall_fraction))%"
    if wall_fraction < 0.8
        return nothing, fraction_text * " (80%보다 적으면 두꺼운 부품으로 본다)"
    end

    group, group_total = connected_wall_groups(catalog, is_wall)
    group_area = [sum(area_m2[group .== number]) for number in 1:group_total]
    facing = [Set{Int}() for _ in 1:group_total]
    for face in eachindex(area_m2), other in opposite[face]
        if is_wall[face] && is_wall[other]
            push!(facing[group[face]], group[other])
            push!(facing[group[other]], group[face])
        end
    end
    unusable = fraction_text * "이지만 판이 T자로 만나거나 양쪽 면이 이어져 한쪽 면만 고를 수 없음"
    chosen = Set{Int}()
    for number in sortperm(group_area; rev=true)
        if number in facing[number]
            return nothing, unusable
        end
        if isempty(intersect(facing[number], chosen))
            push!(chosen, number)
        end
    end
    skin = [face for face in eachindex(area_m2) if is_wall[face] && group[face] in chosen]
    # 고른 면의 넓이 × 두께가 부피에 모자라면 어떤 판이 빠진 것이다.
    if sum(area_m2[skin] .* thickness_m[skin]) < 0.93 * enclosed_volume(catalog.shape)
        return nothing, unusable
    end
    thicknesses_mm = sort!(unique(round.(1e3 .* thickness_m[skin]; sigdigits=3)))
    thickness_text = length(thicknesses_mm) == 1 ? "$(thicknesses_mm[1]) mm" : "$(first(thicknesses_mm))~$(last(thicknesses_mm)) mm"
    wall_thickness_m = [is_wall[face] ? thickness_m[face] : Inf for face in eachindex(area_m2)]
    return ThinWall(skin, wall_thickness_m, wall_fraction), fraction_text * ", 판 두께 $(thickness_text)"
end
