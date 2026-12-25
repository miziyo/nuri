# 내부 유동 옥트리의 칸 크기 정하기: 벽마다 맞은편 벽까지의 폭을 재고, 폭에 칸이 일정한 수만큼 놓이게 나눈다.

const AUTO_CELLS_ACROSS_PASSAGE = 16
# 크기가 다른 칸 사이에 두는 같은 크기 칸의 겹 수
const LEVEL_BUFFER_CELLS = 4
const LARGEST_OCTREE_DEPTH = 5
# 폭이 두 단계의 경계에 있으면 큰 칸을 고른다. 칸이 목표보다 7 %까지 클 수 있다.
const LEVEL_TOLERANCE = 0.1

"""
    internal_octree(region, finest_m; cells_across=16, buffer_cells=4, more=(), chords) -> Octree

벽에서 안쪽으로 곧게 나아가 맞은편 벽까지의 폭 T를 재고, 그 선을 따라 칸 크기가 T / `cells_across`보다 작게 나눈다.
가장 가는 칸은 `finest_m` (m)이다. 크기는 `buffer_cells`칸마다 한 단계씩만 바뀌고, 포트 둘레의 칸은 모두 같은 크기다.
`more`는 더 나눌 칸 (`OctreeKey`)의 목록이다. 같은 형상과 설정으로 만든 나무의 칸 번호를 쓴다 (`cells_to_refine`).
`chords`는 같은 형상과 `finest_m`에서 이미 잰 폭 (`passage_chords`)이다. 안 주면 새로 잰다.
"""
function internal_octree(region::FluidRegion, finest_m::Real; cells_across::Real=AUTO_CELLS_ACROSS_PASSAGE, buffer_cells::Integer=LEVEL_BUFFER_CELLS,
                         more=(), chords=nothing)
    if finest_m <= 0 || cells_across <= 0 || buffer_cells < 2
        throw(ArgumentError("octree needs a positive cell size, cells_across > 0 and buffer_cells >= 2"))
    end
    if chords === nothing
        chords = passage_chords(region, finest_m)
    end
    widest = maximum(chord -> chord.width, chords)
    depth = clamp(floor(Int, log2(widest / cells_across / finest_m) + LEVEL_TOLERANCE), 0, LARGEST_OCTREE_DEPTH)
    root = finest_m * 2.0^depth
    port_levels = [clamp(ceil(Int, log2(root * cells_across / hydraulic_diameter(port)) - LEVEL_TOLERANCE), 0, depth) for port in region.ports]
    lower, upper = port_box(region, [root / 2^level for level in port_levels])
    dims = ntuple(a -> max(ceil(Int, (upper[a] - lower[a] + 4 * finest_m) / root), 2), 3)
    origin = ntuple(a -> (lower[a] + upper[a] - dims[a] * root) / 2, 3)

    # split[k]: 단계 k − 1의 칸 가운데 나눌 것
    split = [Set{NTuple{3, Int}}() for _ in 1:depth]
    function mark!(point, level)
        size = root / 2^(level - 1)
        cell = ntuple(a -> floor(Int, (point[a] - origin[a]) / size), 3)
        if all(a -> 0 <= cell[a] < dims[a] * 2^(level - 1), 1:3)
            push!(split[level], cell)
        end
    end
    for chord in chords
        level = clamp(ceil(Int, log2(root * cells_across / chord.width) - LEVEL_TOLERANCE), 0, depth)
        if level > 0
            step = root / 2^level
            for distance in 0:step:(chord.width + step)
                mark!(add3(chord.start, scale3(chord.direction, min(distance, chord.width))), level)
            end
        end
    end
    # 좁은 통로가 끝나는 자리의 흐름 (넓은 곳으로 나오는 제트)도 가는 칸으로 풀게, 가는 칸의 구역을 `buffer_cells`칸 넓힌다.
    for level in 1:depth
        counts = dims .* 2^(level - 1)
        split[level] = filter(cell -> all(a -> 0 <= cell[a] < counts[a], 1:3), grow_cells(split[level], cld(buffer_cells, 2)))
    end
    for key in more
        if key.level >= depth
            throw(ArgumentError("cell $(key) is already as small as finest_m"))
        end
        push!(split[key.level + 1], (key.i, key.j, key.k))
    end
    return finish_octree(region, split, origin, root, dims, port_levels, buffer_cells)
end

# 단계마다 나눌 칸 (`split[k]`는 단계 k − 1의 칸)으로 옥트리를 만든다. 포트 둘레의 칸은 모두 같은 크기로 맞추고, 크기가 다른 칸 사이에
# 같은 크기 칸을 `buffer_cells`겹 둔다. `port_levels`는 포트마다 가장 낮은 단계다.
function finish_octree(region::FluidRegion, split, origin, root::Real, dims, port_levels, buffer_cells::Integer)
    depth = length(split)
    for _ in 0:depth
        for (number, port) in enumerate(region.ports)
            h = root / 2^port_levels[number]
            zone = is_slanted(port) ? slanted_zone(port, h) : port_zone(port, origin, root, dims, h)
            port_levels[number] = max(port_levels[number], deepest_split(split, zone, origin, root))
            for level in 1:port_levels[number]
                size = root / 2^(level - 1)
                near(cell) = !is_slanted(port) || near_slanted_port(port, h, ntuple(a -> origin[a] + (cell[a] + 0.5) * size, 3), size)
                union!(split[level], Iterators.filter(near, box_cells(zone, origin, size, dims .* 2^(level - 1))))
            end
        end
        for level in depth:-1:2
            grow_parents!(split[level - 1], split[level], buffer_cells, dims .* 2^(level - 2))
        end
    end
    tree = Octree(origin, root, dims)
    for level in 1:depth, cell in split[level]
        NuriGrid3D.split_leaf!(tree, OctreeKey(level - 1, cell...))
    end
    return tree
end

# 벽 조각마다 (시작점, 안쪽 방향, 맞은편 벽까지의 폭). 조각은 폭의 1/4보다 작게 나눈다.
function passage_chords(region::FluidRegion, finest_m::Real)
    catalog = region.wall_region.catalog
    longest = norm3(box_extent(bounding_box(region.shape)))
    chords = @NamedTuple{start::NTuple{3, Float64}, direction::NTuple{3, Float64}, width::Float64}[]
    # 굽은 면은 칸보다 작은 삼각형이 많다. 같은 면의 가까운 조각은 하나만 잰다.
    measured = Set{NTuple{4, Int}}()
    for (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
        if face in region.wall_region.numbers
            corners = map(vertex -> catalog.vertices[vertex], triangle)
            vector = cross3(sub3(corners[2], corners[1]), sub3(corners[3], corners[1]))
            if norm3(vector) > 0
                add_chords!(chords, measured, region, corners, face, scale3(vector, -1 / norm3(vector)), Float64(finest_m), longest)
            end
        end
    end
    return chords
end

function add_chords!(chords, measured, region::FluidRegion, corners, face::Integer, inward, finest_m::Float64, longest::Float64)
    start = scale3(add3(add3(corners[1], corners[2]), corners[3]), 1 / 3)
    place = (Int(face), ntuple(a -> floor(Int, start[a] / (2 * finest_m)), 3)...)
    lengths = ntuple(k -> norm3(sub3(corners[mod1(k + 1, 3)], corners[k])), 3)
    side = argmax(lengths)
    if lengths[side] <= 2 * finest_m && place in measured
        return chords
    end
    width = passage_width(region, start, inward, finest_m, longest)
    if lengths[side] > max(width / 4, finest_m)
        a, b, c = corners[side], corners[mod1(side + 1, 3)], corners[mod1(side + 2, 3)]
        middle = scale3(add3(a, b), 0.5)
        add_chords!(chords, measured, region, (a, middle, c), face, inward, finest_m, longest)
        add_chords!(chords, measured, region, (middle, b, c), face, inward, finest_m, longest)
        return chords
    end
    push!(measured, place)
    push!(chords, (start=start, direction=inward, width=width))
    return chords
end

# 벽까지의 거리만큼씩 나아가 맞은편 벽에 닿는 곳까지의 길이. 포트로 나가면 형상의 가장 긴 길이다.
function passage_width(region::FluidRegion, start, inward, finest_m::Float64, longest::Float64)
    travelled = finest_m / 2
    for _ in 1:100
        gap = NuriGeometry.surface_distance(region.wall_region.selected, add3(start, scale3(inward, travelled)))
        if gap < 0.05 * finest_m || travelled > longest
            break
        end
        travelled += gap
    end
    return clamp(travelled, finest_m, longest)
end

# 포트 단면의 상자를 안쪽 네 칸부터 영역 경계까지 이은 구역
function port_zone(port::FlowPort, origin, root::Real, dims, h::Real)
    lower = ntuple(3) do a
        a != port.axis ? port.lower[a] - 2 * h : (port.side < 0 ? origin[a] : port.plane_m - 4 * h)
    end
    upper = ntuple(3) do a
        a != port.axis ? port.upper[a] + 2 * h : (port.side < 0 ? port.plane_m + 4 * h : origin[a] + dims[a] * root)
    end
    return (lower, upper)
end

box_cells(zone, origin, size::Real, counts) =
    Iterators.product(ntuple(a -> clamp(floor(Int, (zone[1][a] - origin[a]) / size + 1e-9), 0, counts[a] - 1):
                                  clamp(ceil(Int, (zone[2][a] - origin[a]) / size - 1e-9) - 1, 0, counts[a] - 1), 3)...)

# 비스듬한 포트가 쓰는 기둥 (안쪽 네 칸부터 이은 부분의 끝까지, 단면 둘레 두 칸)을 담는 상자
function slanted_zone(port::FlowPort, h::Real)
    corners = [port_point(port, (first_place, second_place, height)) for first_place in (port.lower[1] - 2 * h, port.upper[1] + 2 * h),
               second_place in (port.lower[2] - 2 * h, port.upper[2] + 2 * h), height in (-4 * h, SLANTED_ZONE * WALL_REACH_CELLS * h + h)]
    return (reduce((a, b) -> min.(a, b), corners), reduce((a, b) -> max.(a, b), corners))
end

# 크기가 `size`인 칸이 그 기둥에 닿을 수 있는가
function near_slanted_port(port::FlowPort, h::Real, center, size::Real)
    place = port_coordinates(port, center)
    margin = size * sqrt(3.0) / 2
    return beside_port(port, place, 2 * h + margin) && -4 * h - margin <= place[3] <= SLANTED_ZONE * WALL_REACH_CELLS * h + h + margin
end

# 구역과 겹치는 나눌 칸 가운데 가장 깊은 단계
function deepest_split(split, zone, origin, root::Real)
    for level in length(split):-1:1
        size = root / 2^(level - 1)
        if any(cell -> all(a -> origin[a] + cell[a] * size < zone[2][a] && origin[a] + (cell[a] + 1) * size > zone[1][a], 1:3), split[level])
            return level
        end
    end
    return 0
end

# 나눌 칸 둘레 `buffer`칸을 덮는 부모 칸도 나눈다. 자식 칸 기준으로 2 × `buffer`칸의 겹이 생긴다.
function grow_parents!(parents::Set{NTuple{3, Int}}, cells::Set{NTuple{3, Int}}, buffer::Integer, counts)
    for cell in grow_cells(cells, cld(buffer, 2))
        parent = ntuple(a -> fld(cell[a], 2), 3)
        if all(a -> 0 <= parent[a] < counts[a], 1:3)
            push!(parents, parent)
        end
    end
    return parents
end

# 칸마다 둘레 `margin`칸을 더한 집합
function grow_cells(cells::Set{NTuple{3, Int}}, margin::Integer)
    grown = cells
    for axis in 1:3
        grown = Set(ntuple(a -> cell[a] + (a == axis ? shift : 0), 3) for cell in grown for shift in -margin:margin)
    end
    return grown
end
