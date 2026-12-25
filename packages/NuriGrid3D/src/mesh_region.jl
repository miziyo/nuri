# STL·STEP 형상을 칸마다 매끄러운 조각의 논리식으로 바꾼다. 뾰족한 모서리를 깎지 않고 자르기 위해서다.
# 칸 안에 있는 조각들로 이진 공간 분할 (BSP) 나무를 만든다: 조각 하나로 공간을 둘로 나누고, 남은 조각을 양쪽에 나눠 담는다.

"""
    MeshAtom(shape, surface)

삼각형 표면을 가진 도형 (STL, STEP) 전체. ψ = φ_shape. 칸마다 `localize_region`이 조각들로 바꾼다.
"""
struct MeshAtom{S <: Shape} <: ImplicitAtom
    shape::S
    surface::PatchedSurface
end

atom_value(atom::MeshAtom, x) = signed_distance(atom.shape, x)

"""
    PatchAtom(patch)

표면의 굽은 조각 하나. ψ = `patch_distance` (가장자리 밖에서는 접평면으로 이어진다).
"""
struct PatchAtom <: ImplicitAtom
    patch::SmoothPatch
end

atom_value(atom::PatchAtom, x) = patch_distance(atom.patch, x)

# 이미 논리식에서 빠진 원자의 자리. 번호를 그대로 두려고 쓴다.
struct UnusedAtom <: ImplicitAtom end

atom_value(::UnusedAtom, x) = -Inf

function build_formula!(atoms, shape::Union{TriangleMesh, StepSolid, PlacedSolid}, offset)
    moved = offset == (0.0, 0.0, 0.0) ? shape : Translated(shape, offset)
    return add_atom!(atoms, MeshAtom(moved, patched_surface(moved)))
end

# 칸 안에 있는 표면 조각의 일부 (볼록 다각형)
struct PatchFragment
    patch::Int
    points::Vector{Point3}
end

# 이보다 많으면 조각으로 나누지 않고 거리 함수 하나로 자른다 (칸이 형상에 비해 너무 크다).
const MAX_LOCAL_TRIANGLES = 2000
const MAX_LOCAL_PATCHES = 16
# 칸 크기에 대한 비율: 칸 면에 닿은 삼각형을 넣는 여유, 버리는 넓이, 굽은 조각에서 0으로 보는 거리
const FRAGMENT_MARGIN = 1e-9
const FRAGMENT_AREA = 1e-7
const CURVED_SNAP = 1e-3

"""
    localize_region(region, cube_corner, cube_size) -> ImplicitRegion

정육면체 안에서만 맞는 형상 표현. `MeshAtom`을 다음으로 바꾼다.

- 표면이 칸을 지나지 않으면 참 또는 거짓 상수.
- 지나면 칸 안의 조각들로 만든 `FormulaSplit` 나무. 평면 조각은 `PlaneAtom`이라 정확히 잘린다.
- 삼각형이나 조각이 너무 많으면 그대로 둔다.
"""
function localize_region(region::ImplicitRegion, cube_corner::Point3, cube_size::Float64)
    if !any(atom -> atom isa MeshAtom, region.atoms)
        return region
    end
    atoms = copy(region.atoms)
    replacements = Dict{Int, ImplicitFormula}()
    for (atom_id, atom) in enumerate(region.atoms)
        if atom isa MeshAtom
            replacement = local_formula!(atoms, atom, cube_corner, cube_size)
            if replacement !== nothing
                replacements[atom_id] = replacement
                atoms[atom_id] = UnusedAtom()
            end
        end
    end
    return ImplicitRegion(region.shape, atoms, replace_atoms(region.formula, replacements))
end

"""
    holds_in_children(local_region) -> Bool

칸 하나에서 만든 표현 (`localize_region`)을 그 칸을 나눈 작은 칸에서도 그대로 쓸 수 있으면 참.
평면 조각은 정확하므로 그대로 쓴다. 굽은 조각이 있으면 작은 칸에서 다시 만든다. 굽은 조각은 거리로만 칸과 비교하므로,
표면이 지나지 않거나 닿기만 하는 작은 칸도 걸친 칸으로 보인다. 다시 만들면 온전한 칸으로 알 수 있다.
"""
holds_in_children(local_region::ImplicitRegion) = !any(atom -> atom isa MeshAtom || atom isa PatchAtom, local_region.atoms)

replace_atoms(formula::FormulaAtom, replacements) = get(replacements, formula.id, formula)
replace_atoms(formula::FormulaNot, replacements) = FormulaNot(replace_atoms(formula.part, replacements))
replace_atoms(formula::FormulaAnd, replacements) =
    FormulaAnd(ImplicitFormula[replace_atoms(part, replacements) for part in formula.parts])
replace_atoms(formula::FormulaOr, replacements) =
    FormulaOr(ImplicitFormula[replace_atoms(part, replacements) for part in formula.parts])

function local_formula!(atoms, atom::MeshAtom, cube_corner::Point3, cube_size::Float64)
    center = add3(cube_corner, (cube_size / 2, cube_size / 2, cube_size / 2))
    center_value = atom_value(atom, center)
    if abs(center_value) > sqrt(3.0) / 2 * cube_size * (1 + FRAGMENT_MARGIN)
        return FormulaConstant(center_value < 0)
    end
    fragments = surface_fragments(atom.surface, cube_corner, cube_size)
    if fragments === nothing
        return nothing
    elseif isempty(fragments)
        return FormulaConstant(center_value < 0)
    end
    patch_ids = unique(fragment.patch for fragment in fragments)
    if length(patch_ids) > MAX_LOCAL_PATCHES
        return nothing
    end
    atom_of_patch = Dict{Int, Int}()
    for patch_id in patch_ids
        patch = atom.surface.patches[patch_id]
        push!(atoms, patch.is_plane ? PlaneAtom(patch.normal, patch.offset_m) : PatchAtom(patch))
        atom_of_patch[patch_id] = length(atoms)
    end
    return split_formula(fragments, atom.surface.patches, atom_of_patch, cube_size)
end

# 정육면체와 겹치는 삼각형을 정육면체로 자른 다각형들. 너무 많으면 nothing이다.
function surface_fragments(surface::PatchedSurface, cube_corner::Point3, cube_size::Float64)
    margin = FRAGMENT_MARGIN * cube_size
    lo = cube_corner .- margin
    hi = cube_corner .+ (cube_size + margin)
    mesh = surface.mesh
    fragments = PatchFragment[]
    visited = 0
    stack = [1]
    while !isempty(stack)
        node = mesh.tree.nodes[pop!(stack)]
        if any(node.lo .> hi) || any(node.hi .< lo)
            continue
        end
        if node.first_child != 0
            push!(stack, node.first_child, node.second_child)
            continue
        end
        for item in node.first_item:node.last_item
            triangle_index = mesh.tree.order[item]
            visited += 1
            if visited > MAX_LOCAL_TRIANGLES
                return nothing
            end
            points = Point3[mesh.vertices[vertex] for vertex in mesh.triangles[triangle_index]]
            for axis in 1:3
                points = clip_polygon(points, [point[axis] - hi[axis] for point in points])
                points = clip_polygon(points, [lo[axis] - point[axis] for point in points])
            end
            if polygon_area(points) > FRAGMENT_AREA * cube_size^2
                push!(fragments, PatchFragment(surface.triangle_patch[triangle_index], points))
            end
        end
    end
    return fragments
end

# 볼록 다각형에서 v ≤ 0인 부분 (v는 꼭짓점 값의 1차 보간)
function clip_polygon(points::Vector{Point3}, values::Vector{Float64})
    if all(<=(0), values)
        return points
    end
    kept = Point3[]
    for index in eachindex(points)
        following = mod1(index + 1, length(points))
        if values[index] <= 0
            push!(kept, points[index])
        end
        if (values[index] < 0 && values[following] > 0) || (values[index] > 0 && values[following] < 0)
            push!(kept, edge_crossing(points, values, index, following))
        end
    end
    return kept
end

function polygon_area(points::Vector{Point3})
    total = (0.0, 0.0, 0.0)
    for index in 2:(length(points) - 1)
        total = add3(total, cross3(sub3(points[index], points[1]), sub3(points[index + 1], points[1])))
    end
    return norm3(total) / 2
end

"""
    split_formula(fragments, patches, atom_of_patch, cube_size) -> FormulaSplit

칸 안의 조각들로 BSP 나무를 만든다. 나누는 조각의 뒤 (ψ ≤ 0)에 다른 조각이 없으면 그쪽은 모두 안이고,
앞에 다른 조각이 없으면 그쪽은 모두 밖이다. 있으면 그 조각들로 되풀이한다.
평면을 먼저, 그 안에서는 다른 조각을 적게 자르는 것을 먼저 쓴다.
"""
function split_formula(fragments::Vector{PatchFragment}, patches, atom_of_patch, cube_size::Float64)
    patch_ids = unique(fragment.patch for fragment in fragments)
    planes = [patch_id for patch_id in patch_ids if patches[patch_id].is_plane]
    candidates = isempty(planes) ? patch_ids : planes
    best = nothing
    for patch_id in candidates
        behind, ahead = divide_fragments(fragments, patch_id, patches[patch_id], cube_size)
        cost = length(behind) + length(ahead)
        if best === nothing || cost < best[1]
            best = (cost, patch_id, behind, ahead)
        end
    end
    _, patch_id, behind, ahead = best
    inside_part = isempty(behind) ? FormulaConstant(true) : split_formula(behind, patches, atom_of_patch, cube_size)
    outside_part = isempty(ahead) ? FormulaConstant(false) : split_formula(ahead, patches, atom_of_patch, cube_size)
    return FormulaSplit(atom_of_patch[patch_id], inside_part, outside_part)
end

# 나누는 조각을 뺀 나머지를 ψ ≤ 0 쪽과 ψ ≥ 0 쪽으로 나눈다. 같은 평면에 있는 조각은 버린다.
function divide_fragments(fragments, splitter::Int, patch::SmoothPatch, cube_size::Float64)
    behind = PatchFragment[]
    ahead = PatchFragment[]
    snap = patch.is_plane ? max(FRAGMENT_MARGIN * cube_size, 2 * patch.flatness_m) : CURVED_SNAP * cube_size
    least_area = FRAGMENT_AREA * cube_size^2
    for fragment in fragments
        if fragment.patch == splitter
            continue
        end
        # 굽은 조각은 다각형 가운데에서 부호가 바뀔 수 있어 중심과 잇는 삼각형들로 나눠 본다.
        pieces = patch.is_plane ? [fragment.points] : polygon_fan(fragment.points)
        values = [Float64[patch_distance(patch, point) for point in piece] for piece in pieces]
        lowest = minimum(minimum, values)
        highest = maximum(maximum, values)
        if highest <= snap && lowest >= -snap
            continue
        elseif highest <= snap
            push!(behind, fragment)
            continue
        elseif lowest >= -snap
            push!(ahead, fragment)
            continue
        end
        for (piece, piece_values) in zip(pieces, values)
            for (side, sign) in ((behind, 1.0), (ahead, -1.0))
                points = clip_polygon(piece, sign .* piece_values)
                if polygon_area(points) > least_area
                    push!(side, PatchFragment(fragment.patch, points))
                end
            end
        end
    end
    return behind, ahead
end

function polygon_fan(points::Vector{Point3})
    center = scale3(reduce(add3, points), 1 / length(points))
    return [Point3[center, points[index], points[mod1(index + 1, length(points))]] for index in eachindex(points)]
end
