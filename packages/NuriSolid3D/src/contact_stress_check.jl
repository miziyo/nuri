# 접촉 해석의 최대 응력: 이론 응력이 무한대인 자리를 빼고, 요소가 큰 해와 견준다.

# 부품의 최대 응력이 이 비율보다 많이 바뀌면 최대 응력이 정해지지 않은 것으로 본다.
const LARGEST_CONTACT_STRESS_CHANGE = 0.05
# 다른 부품의 표면에서 이 비율 × (작은 쪽 요소 크기) 안에 있는 모서리는 맞닿은 것으로 본다. 겹쳐 그린 나사도 여기에 든다.
const TOUCHING_EDGE_RATIO = 0.1

"""
    PartStress

부품 하나의 최대 von Mises 응력과 소성 변형률.
- `stress_pa`, `point`: 뺀 자리 밖의 최대 응력과 그 자리.
- `coarse_pa`: 요소가 큰 해에서 같은 자리를 빼고 잰 값.
- `exclusion`: 뺀 자리 (`spots`가 비어 있으면 빼지 않음).
- `plastic_strain`, `plastic_point`, `coarse_plastic_strain`: 같은 자리를 빼고 잰 가장 큰 누적 소성 변형률, 그 자리, 요소가 큰 해의 값. 탄성 부품이면 0이다.
"""
struct PartStress
    stress_pa::Float64
    point::Point3
    coarse_pa::Float64
    exclusion::StressExclusion
    plastic_strain::Float64
    plastic_point::Point3
    coarse_plastic_strain::Float64
end

PartStress(stress_pa, point, coarse_pa, exclusion) = PartStress(stress_pa, point, coarse_pa, exclusion, 0.0, (0.0, 0.0, 0.0), 0.0)

# 응력이 무한대일 수 있는 자리 한 가지. `is_always`면 응력이 정해졌는지와 무관하게 뺀다 (모서리의 응력은 언제나 무한대다).
struct SingularPlace
    description::String
    segments::Vector{NTuple{2, Point3}}
    face::Union{Nothing, SurfaceSelector}
    is_always::Bool
end

is_near(place::SingularPlace, point, distance_m) =
    place.face === nothing ? any(segment -> segment_distance(segment, point) <= distance_m, place.segments) : face_distance(place.face, point) <= distance_m

"""
    contact_part_stresses(coarse, fine) -> Vector{PartStress}

부품마다 최대 응력을 두 격자에서 잰다. 최대 응력이 아래 자리에서 나면 그 둘레를 빼고 다시 잰다.

- 둥글기가 없는 오목한 모서리, 붙인 자리의 끝: 이론 응력이 언제나 무한대다.
- 떨어질 수 있는 접촉이 끝나는 모서리, 면에 나란한 변위를 잡은 고정 면: 응력이 $(round(Int, 100 * LARGEST_CONTACT_STRESS_CHANGE))%보다 많이 바뀔 때만 뺀다.

빼는 거리는 `automatic_singular_distance`와 `coarse`의 요소 크기 가운데 큰 값이다. 모서리가 든 요소에서는 요소 전체의 응력이 흔들리기 때문이다.
모서리는 삼각형 표면이 있는 형상 (STEP)에서만 찾는다.
"""
function contact_part_stresses(coarse::ContactSolution, fine::ContactSolution)
    edges = [sharp_edges(part.problem.mesh.shape) for part in fine.parts]
    return map(eachindex(fine.parts)) do number
        shape = fine.parts[number].problem.mesh.shape
        distance_m = max(automatic_singular_distance(shape)[1], largest_element_size(coarse.parts[number].problem.mesh))
        places = singular_places(fine.parts, [summary.pair for summary in fine.contacts], number, edges, distance_m)
        return part_stress(coarse.solutions[number], fine.solutions[number], places, empty_exclusion(shape, distance_m))
    end
end

# 모서리를 `push_place!`로만 더하는 빈 영역
empty_exclusion(shape::Shape, distance_m) =
    StressExclusion(shape, distance_m, SurfaceSelector[], false, ExcludedStress[], NTuple{2, Point3}[], Dict{NTuple{3, Int}, Vector{Point3}}())

largest_element_size(mesh::SolidMesh) = maximum(position -> element_size(mesh, position), eachindex(mesh.active_elements))

function part_stress(coarse::SolidSolution, fine::SolidSolution, places, exclusion::StressExclusion)
    measured(solution) = largest_von_mises(solution, isempty(exclusion.spots) ? nothing : exclusion)
    (stress_pa, point), (coarse_pa, coarse_point) = measured(fine), measured(coarse)
    remaining = copy(places)
    while !isempty(remaining)
        is_unsettled = abs(stress_pa - coarse_pa) > LARGEST_CONTACT_STRESS_CHANGE * stress_pa
        next = findfirst(place -> (place.is_always || is_unsettled) && is_near(place, point, exclusion.distance_m), remaining)
        spot = (stress_pa, point)
        if next === nothing && is_unsettled
            # 요소가 큰 해의 최대 응력만 그 자리에 있다. 고운 해의 최대 응력은 빼지 않으므로 큰 해의 값을 적는다.
            next = findfirst(place -> is_near(place, coarse_point, exclusion.distance_m), remaining)
            spot = (coarse_pa, coarse_point)
        end
        if next === nothing
            break
        end
        place = popat!(remaining, next)
        push_place!(exclusion, place, ExcludedStress(place.description, spot...))
        next_fine, next_coarse = measured(fine), measured(coarse)
        # 남는 곳이 없으면 빼지 않는다.
        if next_fine[1] <= 0 || next_coarse[1] <= 0
            remove_place!(exclusion, place)
            continue
        end
        (stress_pa, point), (coarse_pa, coarse_point) = next_fine, next_coarse
    end
    plastic_strain, plastic_point = largest_plastic_strain(fine, exclusion)
    return PartStress(stress_pa, point, coarse_pa, exclusion, plastic_strain, plastic_point, largest_plastic_strain(coarse, exclusion)[1])
end

function push_place!(exclusion::StressExclusion, place::SingularPlace, spot::ExcludedStress)
    push!(exclusion.spots, spot)
    if place.face === nothing
        append!(exclusion.corner_segments, place.segments)
        exclusion.sharp_corners = true
    else
        push!(exclusion.faces, place.face)
    end
    return exclusion
end

function remove_place!(exclusion::StressExclusion, place::SingularPlace)
    pop!(exclusion.spots)
    if place.face === nothing
        resize!(exclusion.corner_segments, length(exclusion.corner_segments) - length(place.segments))
    else
        pop!(exclusion.faces)
    end
    return exclusion
end

# 부품 `number`에서 응력이 무한대일 수 있는 자리들
function singular_places(parts::Vector{SolidPart}, pairs, number::Integer, edges, distance_m)
    places = SingularPlace[]
    own_corners = [edge.segment for edge in edges[number] if edge.is_concave]
    push!(places, SingularPlace("둥글기가 없는 오목한 모서리", own_corners, nothing, true))
    for pair in pairs
        if number ∉ (pair.part_a, pair.part_b)
            continue
        end
        other = number == pair.part_a ? pair.part_b : pair.part_a
        is_bonded = pair.kind == :bonded
        description = is_bonded ? "$(parts[other].name)에 붙인 자리의 끝" : "$(parts[other].name)에 닿은 자리가 끝나는 모서리"
        segments = [touching_segments(parts, edges, number, other, distance_m); touching_segments(parts, edges, other, number, distance_m)]
        push!(places, SingularPlace(description, segments, nothing, is_bonded))
    end
    for (position, support) in enumerate(parts[number].problem.supports)
        if restrains_tangent(support)
            push!(places, SingularPlace("고정 면 $(position)", NTuple{2, Point3}[], support.face.selector, false))
        end
    end
    return filter(place -> place.face !== nothing || !isempty(place.segments), places)
end

# 부품 `owner`의 날카로운 모서리 가운데 부품 `other`의 표면에 놓인 부분. 긴 모서리는 `distance_m` / 4보다 짧게 잘라서 본다.
function touching_segments(parts, edges, owner::Integer, other::Integer, distance_m)
    shape = parts[other].problem.mesh.shape
    box = bounding_box(shape)
    tolerance_m = TOUCHING_EDGE_RATIO * min(smallest_element_size(parts[owner].problem.mesh), smallest_element_size(parts[other].problem.mesh))
    found = NTuple{2, Point3}[]
    for edge in edges[owner], piece in segment_pieces(edge.segment, distance_m / 4)
        middle = scale3(add3(piece...), 0.5)
        is_in_box = all(axis -> box.lo[axis] - tolerance_m <= middle[axis] <= box.hi[axis] + tolerance_m, 1:3)
        if is_in_box && abs(signed_distance(shape, middle)) <= tolerance_m
            push!(found, piece)
        end
    end
    return found
end

function segment_pieces((a, b), longest_m)
    along = sub3(b, a)
    count = max(1, ceil(Int, norm3(along) / longest_m))
    corner(k) = add3(a, scale3(along, k / count))
    return [(corner(k - 1), corner(k)) for k in 1:count]
end

# 가장 큰 최대 응력에 대한, 부품마다 두 격자의 최대 응력의 차이.
# 응력이 작은 부품의 차이는 강도에 영향이 없으므로 가장 큰 응력으로 나눈다.
function part_stress_changes(stresses::Vector{PartStress})
    largest_pa = maximum(stress -> stress.stress_pa, stresses)
    return [largest_pa > 0 ? abs(stress.stress_pa - stress.coarse_pa) / largest_pa : 0.0 for stress in stresses]
end

# 두 격자의 최대 소성 변형률의 차이 / (소성 변형률 + 항복할 때의 탄성 변형률). `plastic_change`와 같은 비율이다. 탄성 부품이면 0이다.
function plastic_strain_change(part::SolidPart, stress::PartStress)
    curve = part.problem.yield_curve
    if curve === nothing
        return 0.0
    end
    yield_strain = curve.stresses_pa[1] / part.problem.material.youngs_modulus_pa
    return abs(stress.coarse_plastic_strain - stress.plastic_strain) / (stress.plastic_strain + yield_strain)
end
