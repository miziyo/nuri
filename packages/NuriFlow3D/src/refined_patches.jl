# 벽 옆의 칸만 가늘게 나눈 격자의 자리 고르기. 형상 전체를 덮는 균일 격자 (단계 1) 위에, 칸 크기가 절반인 조각 (단계 2, 3, …)을 겹겹이 얹는다.
# 조각은 앞 단계의 칸을 2 × 2 × 2로 나눈 것이고, 고른 벽에서 가까운 칸만 푼다. 단계마다 균일 격자의 난류 식을 그대로 쓴다.
#
# 단계의 배열에는 풀지 않는 자리의 값도 채운다. 그래야 식이 이웃 값을 읽을 수 있다 (`LevelExchange`).
#   더 가는 단계가 덮은 자리: 가는 값의 평균
#   조각의 둘레 `PATCH_HALO_CELLS`칸: 굵은 값의 보간

const PATCH_HALO_CELLS = 5
# 조각의 가장자리와 다음 단계의 조각 사이에 두는 칸의 겹 수 (앞 단계의 칸)
const PATCH_MARGIN_CELLS = 4
# 포트의 단면과 그 안쪽 몇 칸은 첫 단계의 칸으로 푼다.
const PORT_CLEARANCE_CELLS = 6

"""
    PatchPlan

단계 하나의 자리. `grid`는 단계의 격자, `low`는 격자의 첫 칸을 담는 앞 단계 칸의 번호, `offset`은 첫 칸의 전체 번호 (0부터)다.
`region`은 이 격자에 닿은 대칭면만 남긴 영역이다. `is_own[칸]`은 이 단계에서 푸는 칸, `is_covered[칸]`은 다음 단계가 나눈 칸,
`is_near[칸]`은 푸는 칸과 그 둘레 `PATCH_HALO_CELLS`칸, `is_solved[칸]`은 유체가 있는 칸이다.
"""
struct PatchPlan
    grid::StaggeredGrid
    low::CartesianIndex{3}
    offset::NTuple{3, Int}
    region::FluidRegion
    is_own::BitArray{3}
    is_covered::BitArray{3}
    is_near::BitArray{3}
    is_solved::BitArray{3}
    cuts::WallCuts
end

PatchPlan(plan::PatchPlan, cuts::WallCuts, is_solved::BitArray{3}) =
    PatchPlan(plan.grid, plan.low, plan.offset, plan.region, plan.is_own, plan.is_covered, plan.is_near, is_solved, cuts)

# 단계의 칸 번호를 담는 앞 단계의 칸 번호
parent_cell(low::CartesianIndex{3}, cell::CartesianIndex{3}) = CartesianIndex(ntuple(a -> low[a] + fld(cell[a] - 2, 2), 3))
# 앞 단계의 칸을 나눈 여덟 칸 가운데 가장 아래 칸
first_child(low::CartesianIndex{3}, parent::CartesianIndex{3}) = CartesianIndex(ntuple(a -> 2 * (parent[a] - low[a]) + 2, 3))

"""
    plan_patches(region, grid, refinement) -> Vector{PatchPlan}

첫 단계의 격자 `grid`에서 시작해 단계마다 나눌 칸을 고른다. 포트에서 가까운 칸은 나누지 않는다.
가는 단계의 조각은 앞 단계의 조각 안에 `PATCH_MARGIN_CELLS`칸 넘게 들어가게 앞 단계를 넓힌다.
"""
function plan_patches(region::FluidRegion, grid::StaggeredGrid, refinement::WallRefinement)
    chosen = refinement.faces === nothing ? region.wall_region : FaceRegion(region.wall_region.catalog, refinement.faces)
    levels = refinement.levels
    # 단계마다의 전체 격자에서 나눌 칸. 번호는 0부터 센다.
    marked = [Set{NTuple{3, Int}}() for _ in 1:levels]
    for level in 1:levels
        h = grid.h / 2^(level - 1)
        reach_m = refinement.layer_cells * h
        for place in wall_layer_cells(chosen, region, grid, level, reach_m, refinement.boxes)
            push!(marked[level], place)
        end
    end
    for level in levels:-1:2
        counts = grid.dims .* 2^(level - 2)
        for cell in grow_cells(marked[level], PATCH_MARGIN_CELLS)
            parent = ntuple(a -> fld(cell[a], 2), 3)
            if all(a -> 0 <= parent[a] < counts[a], 1:3)
                push!(marked[level - 1], parent)
            end
        end
    end
    remove_port_cells!(marked, region, grid)

    places = NamedTuple[]
    own = falses(array_size(grid))
    own[interior_cells(grid)] .= true
    low, offset = CartesianIndex(2, 2, 2), (0, 0, 0)
    for level in 1:(levels + 1)
        covered = falses(array_size(grid))
        push!(places, (grid=grid, low=low, offset=offset, is_own=own, is_covered=covered))
        if level > levels || isempty(marked[level])
            break
        end
        for cell in marked[level]
            covered[CartesianIndex(ntuple(a -> cell[a] - offset[a] + 2, 3))] = true
        end
        own .&= .!covered
        inside = findall(covered)
        margin = cld(PATCH_HALO_CELLS + 1, 2)
        lower = CartesianIndex(ntuple(a -> max(minimum(cell -> cell[a], inside) - margin, 2), 3))
        upper = CartesianIndex(ntuple(a -> min(maximum(cell -> cell[a], inside) + margin, grid.dims[a] + 1), 3))
        finer = StaggeredGrid(ntuple(a -> grid.origin[a] + (lower[a] - 2) * grid.h, 3), grid.h / 2, ntuple(a -> 2 * (upper[a] - lower[a] + 1), 3))
        next_own = falses(array_size(finer))
        for cell in interior_cells(finer)
            next_own[cell] = covered[parent_cell(lower, cell)]
        end
        offset = ntuple(a -> 2 * (offset[a] + lower[a] - 2), 3)
        grid, low, own = finer, lower, next_own
    end
    if length(places) == 1
        throw(ArgumentError("wall refinement found no wall cells to refine; check the face numbers and the distance to the ports"))
    end
    regions = [flush_region(region, place.grid) for place in places]
    walls = [measure_walls(place.grid, part; turbulent=true) for (place, part) in zip(places, regions)]
    apertures = last.(walls)
    close_composite_dead_ends!(apertures, places)
    return map(eachindex(places)) do level
        place = places[level]
        cuts = WallCuts(place.grid, regions[level], first(walls[level]), apertures[level]; turbulent=true, solves=(cell, d) -> solves_face(place, cell, d))
        return PatchPlan(place.grid, place.low, place.offset, regions[level], place.is_own, place.is_covered, grow_mask(place.is_own, PATCH_HALO_CELLS),
                         open_cells(place.grid, apertures[level]), cuts)
    end
end

# 속도 면은 양쪽 칸 가운데 더 가는 단계가 푼다.
function solves_face(place, cell::CartesianIndex{3}, d::Integer)
    other = cell - unit_offset(d)
    return (place.is_own[cell] || place.is_own[other]) && !place.is_covered[cell] && !place.is_covered[other]
end

function grow_mask(mask::BitArray{3}, cells::Integer)
    grown = mask
    for axis in 1:3
        wider = copy(grown)
        count = size(mask, axis)
        for shift in 1:min(cells, count - 1)
            selectdim(wider, axis, 1:(count - shift)) .|= selectdim(grown, axis, (1 + shift):count)
            selectdim(wider, axis, (1 + shift):count) .|= selectdim(grown, axis, 1:(count - shift))
        end
        grown = wider
    end
    return grown
end

# 굵은 속도 면 하나를 나눈 가는 면 네 개
function face_children(low::CartesianIndex{3}, cell::CartesianIndex{3}, d::Integer)
    base = first_child(low, cell)
    first_axis, second_axis = tangent_axes(d)
    return (base, base + unit_offset(first_axis), base + unit_offset(second_axis), base + unit_offset(first_axis) + unit_offset(second_axis))
end

# 굵은 칸 하나를 나눈 가는 칸 여덟 개
cell_children(low::CartesianIndex{3}, cell::CartesianIndex{3}) = [first_child(low, cell) + shift for shift in CartesianIndices((0:1, 0:1, 0:1))]

# 단계가 섞인 격자에서도 열린 면이 하나뿐인 칸을 막는다 (`close_dead_ends!`). 그 뒤에, 나눈 면의 열린 넓이를 가는 면의 평균으로 바꾼다.
function close_composite_dead_ends!(apertures, places)
    # 칸 하나의 열린 면들 (단계, 면의 번호, 면 너머 칸의 단계와 번호)
    function open_faces(level, cell)
        found = Tuple{Int, CartesianIndex{4}, Int, CartesianIndex{3}}[]
        place = places[level]
        for d in 1:3, shift in 0:1
            face, neighbor = cell + shift * unit_offset(d), cell + (2 * shift - 1) * unit_offset(d)
            if place.is_covered[neighbor]
                finer = places[level + 1]
                for child in face_children(finer.low, face, d)
                    if apertures[level + 1][child, d] > 0
                        push!(found, (level + 1, CartesianIndex(child, d), level + 1, shift == 1 ? child : child - unit_offset(d)))
                    end
                end
            elseif apertures[level][face, d] > 0
                is_coarser = level > 1 && !place.is_own[neighbor] && neighbor in interior_cells(place.grid)
                push!(found, (level, CartesianIndex(face, d), is_coarser ? level - 1 : level, is_coarser ? parent_cell(place.low, neighbor) : neighbor))
            end
        end
        return found
    end
    waiting = [(level, cell) for (level, place) in enumerate(places) for cell in findall(place.is_own)]
    while !isempty(waiting)
        level, cell = pop!(waiting)
        if cell ∉ interior_cells(places[level].grid) || !places[level].is_own[cell]
            continue
        end
        faces = open_faces(level, cell)
        if length(faces) == 1
            face_level, face, neighbor_level, neighbor = faces[1]
            apertures[face_level][face] = 0.0
            push!(waiting, (neighbor_level, neighbor))
        end
    end
    for level in (length(places) - 1):-1:1
        place, finer = places[level], places[level + 1]
        for cell in findall(place.is_covered), d in 1:3, face in (cell, cell + unit_offset(d))
            apertures[level][face, d] = sum(child -> apertures[level + 1][child, d], face_children(finer.low, face, d)) / 4
        end
    end
    return apertures
end

# 고른 벽에서 `reach_m` 안에 있거나 상자 안에 있는, 유체가 있을 수 있는 칸 (단계 `level`의 전체 번호, 0부터)
function wall_layer_cells(chosen::FaceRegion, region::FluidRegion, grid::StaggeredGrid, level::Integer, reach_m::Real, boxes)
    h = grid.h / 2^(level - 1)
    found = Set{NTuple{3, Int}}()
    lists = [NTuple{3, Int}[] for _ in 1:grid.dims[2]]
    Threads.@threads for row in 1:grid.dims[2]
        for layer in 1:grid.dims[3], column in 1:grid.dims[1]
            base = CartesianIndex(column + 1, row + 1, layer + 1)
            center = cell_center(grid, base)
            in_reach = NuriGeometry.surface_distance(chosen.selected, inside_symmetry(region, center)) <= reach_m + sqrt(3) * grid.h
            in_box = any(box -> all(a -> box[1][a] - grid.h <= center[a] <= box[2][a] + grid.h, 1:3), boxes)
            if !in_reach && !in_box
                continue
            end
            parts = 2^(level - 1)
            for shift in CartesianIndices((0:(parts - 1), 0:(parts - 1), 0:(parts - 1)))
                cell = ntuple(a -> (base[a] - 2) * parts + shift[a], 3)
                position = ntuple(a -> grid.origin[a] + (cell[a] + 0.5) * h, 3)
                near_wall = in_reach && NuriGeometry.surface_distance(chosen.selected, inside_symmetry(region, position)) <= reach_m
                boxed = in_box && any(box -> all(a -> box[1][a] <= position[a] <= box[2][a], 1:3), boxes)
                if (near_wall || boxed) && wall_distance(region, position, WALL_REACH_CELLS * h) > -h
                    push!(lists[row], cell)
                end
            end
        end
    end
    foreach(list -> union!(found, list), lists)
    return found
end

function remove_port_cells!(marked, region::FluidRegion, grid::StaggeredGrid)
    clearance = PORT_CLEARANCE_CELLS * grid.h
    for (level, cells) in enumerate(marked)
        h = grid.h / 2^(level - 1)
        # 단계마다 조금씩 더 물러나야 조각이 앞 단계 안에 머문다.
        distance = clearance + (level - 1) * (PATCH_MARGIN_CELLS + 1) * grid.h
        filter!(cells) do cell
            position = ntuple(a -> grid.origin[a] + (cell[a] + 0.5) * h, 3)
            return !any(region.ports) do port
                place = port_coordinates(port, position)
                # 축에 수직인 포트의 `lower`, `upper`는 좌표이므로 상자로 본다.
                within = is_slanted(port) ? beside_port(port, place, 2 * grid.h) :
                         all(a -> a == port.axis || port.lower[a] - 2 * grid.h <= position[a] <= port.upper[a] + 2 * grid.h, 1:3)
                return within && place[3] > -distance
            end
        end
    end
    return marked
end

# 격자의 끝에 정확히 놓인 대칭면만 남긴 영역. 다른 대칭면은 이 격자에 닿지 않는다.
function flush_region(region::FluidRegion, grid::StaggeredGrid)
    is_flush(plane) = abs(plane.plane_m - (plane.side < 0 ? grid.origin : domain_upper(grid))[plane.axis]) < 1e-6 * grid.h
    return FluidRegion(region.shape, region.ports, region.walls, region.wall_region, region.other_shapes, region.nudge_m, region.slanted_reach_m,
                       filter(is_flush, region.symmetry))
end
