# 옥트리 잎 칸 위 유한 체적 격자: 칸 목록과 면 목록 (작업 107).
# 잎 칸 크기가 다를 수 있다 (2:1 균형). 굵은 칸과 가는 칸이 맞닿은 면은 가는 칸 면 하나씩 따로 둔다.

"""
    OctreeFlowMesh

옥트리 잎 칸 위의 유한 체적 격자.

칸 (번호 c):
- `keys[c]`: 옥트리 번호, `centers[c]` (m), `sizes[c]` 변 길이 h (m), `volumes[c]` = h³ (m³)

면 (번호 f): 축 `face_axis[f]`에 수직인 면. `face_lower[f]`는 축 방향 아래쪽 칸, `face_upper[f]`는 위쪽 칸이다.
영역 경계 면은 바깥쪽 칸 번호가 0이고 `face_boundary[f]` = (축, 쪽) 번호 (아래 쪽 1, 위 쪽 2)를 가진다.
- `face_area[f]` (m²): 두 칸 중 작은 칸의 면 넓이
- `face_center[f]` (m): 작은 칸 면의 중심
- `face_distance[f]` (m): 두 칸 중심의 축 방향 거리 (h_아래 + h_위)/2. 경계 면은 칸 중심에서 면까지 h/2

`cell_faces[c]`: 칸 c의 면 번호와 바깥 법선 부호 (+1: 면이 칸의 위쪽, −1: 아래쪽).
"""
struct OctreeFlowMesh
    origin::NTuple{3, Float64}
    root_size_m::Float64
    root_dims::NTuple{3, Int}
    keys::Vector{OctreeKey}
    index::Dict{OctreeKey, Int}
    centers::Vector{NTuple{3, Float64}}
    sizes::Vector{Float64}
    volumes::Vector{Float64}
    face_axis::Vector{Int}
    face_lower::Vector{Int}
    face_upper::Vector{Int}
    face_boundary::Vector{Int}
    face_area::Vector{Float64}
    face_center::Vector{NTuple{3, Float64}}
    face_distance::Vector{Float64}
    cell_faces::Vector{Vector{Tuple{Int, Int}}}
end

"""
    OctreeFlowMesh(tree) -> OctreeFlowMesh

2:1 균형을 맞춘 옥트리 (`NuriGrid3D.Octree`)의 잎으로 칸과 면 목록을 만든다.

면 만들기 규칙 (한 면을 한 번만 만든다):
1. 같은 크기 이웃: 위쪽 (side = +1) 면만 만든다.
2. 더 큰 이웃: 작은 칸 쪽에서 만든다 (면 넓이 = 작은 칸 면).
3. 이웃이 없음: 영역 경계 면.
"""
function OctreeFlowMesh(tree::Octree)
    keys = leaf_keys(tree)
    index = Dict{OctreeKey, Int}()
    for (c, key) in enumerate(keys)
        index[key] = c
    end
    count = length(keys)
    centers = [NuriGrid3D.cell_center(tree, key) for key in keys]
    sizes = [NuriGrid3D.cell_size(tree, key) for key in keys]
    volumes = sizes .^ 3
    face_axis = Int[]
    face_lower = Int[]
    face_upper = Int[]
    face_boundary = Int[]
    face_area = Float64[]
    face_center = NTuple{3, Float64}[]
    face_distance = Float64[]
    cell_faces = [Tuple{Int, Int}[] for _ in 1:count]
    for (c, key) in enumerate(keys)
        h = sizes[c]
        for axis in 1:3
            for side in (-1, 1)
                neighbors = face_neighbors(tree, key, axis, side)
                center = centers[c]
                position = ntuple(a -> a == axis ? center[a] + side * h / 2 : center[a], 3)
                if isempty(neighbors)
                    # 영역 경계
                    boundary = 2 * (axis - 1) + (side < 0 ? 1 : 2)
                    push_face!(face_axis, face_lower, face_upper, face_boundary, face_area, face_center, face_distance,
                               axis, side < 0 ? 0 : c, side < 0 ? c : 0, boundary, h^2, position, h / 2)
                    push!(cell_faces[c], (length(face_axis), side))
                    continue
                end
                if length(neighbors) > 1
                    # 더 잘게 나뉜 이웃: 그쪽 칸들이 면을 만든다.
                    continue
                end
                neighbor = index[neighbors[1]]
                neighbor_h = sizes[neighbor]
                same_size = abs(neighbor_h - h) < 1e-12 * h
                if same_size && side < 0
                    continue
                end
                lower = side > 0 ? c : neighbor
                upper = side > 0 ? neighbor : c
                push_face!(face_axis, face_lower, face_upper, face_boundary, face_area, face_center, face_distance,
                           axis, lower, upper, 0, h^2, position, (h + neighbor_h) / 2)
                face = length(face_axis)
                push!(cell_faces[c], (face, side))
                push!(cell_faces[neighbor], (face, -side))
            end
        end
    end
    return OctreeFlowMesh(tree.origin, tree.root_size_m, tree.root_dims, keys, index, centers, sizes, volumes,
                          face_axis, face_lower, face_upper, face_boundary, face_area, face_center, face_distance, cell_faces)
end

function push_face!(face_axis, face_lower, face_upper, face_boundary, face_area, face_center, face_distance,
                    axis, lower, upper, boundary, area, position, distance)
    push!(face_axis, axis)
    push!(face_lower, lower)
    push!(face_upper, upper)
    push!(face_boundary, boundary)
    push!(face_area, area)
    push!(face_center, position)
    push!(face_distance, distance)
    return nothing
end

"""
    cell_count(mesh) / face_count(mesh)

칸 수와 면 수.
"""
cell_count(mesh::OctreeFlowMesh) = length(mesh.keys)
face_count(mesh::OctreeFlowMesh) = length(mesh.face_axis)

"""
    locate_cell(mesh, point) -> Int

점 `point` (m)를 담는 잎 칸 번호. 영역 밖이면 가장 가까운 안쪽 칸 (경계 위 점 처리).
"""
function locate_cell(mesh::OctreeFlowMesh, point)
    deepest = maximum(key.level for key in mesh.keys)
    scale = 2^deepest
    fine_size = mesh.root_size_m / scale
    indices = ntuple(3) do a
        raw = floor(Int, (point[a] - mesh.origin[a]) / fine_size)
        clamp(raw, 0, mesh.root_dims[a] * scale - 1)
    end
    for level in deepest:-1:0
        shift = deepest - level
        key = OctreeKey(level, indices[1] >> shift, indices[2] >> shift, indices[3] >> shift)
        found = get(mesh.index, key, 0)
        if found != 0
            return found
        end
    end
    throw(ArgumentError("point $(point) is not inside the octree mesh"))
end

"""
    refine_near_body(tree, shape; max_level, band_cells=4) -> Octree

몸 근처 칸을 `max_level`까지 나눈다: 칸 중심의 부호 거리 |φ| < (√3/2 + `band_cells`) h이면 나눈다.
그 뒤 2:1 균형을 맞춘다. 몸 주변에 가장 가는 칸이 몇 겹 (`band_cells`) 쌓여 BDIM 전이층 (폭 2h)과
표면 힘 표본점 (3h 밖)이 모두 가장 가는 칸에 든다.
"""
function refine_near_body(tree::Octree, shape::Shape; max_level::Integer, band_cells::Real=4)
    rule = (current, key) -> begin
        h = NuriGrid3D.cell_size(current, key)
        center = NuriGrid3D.cell_center(current, key)
        abs(signed_distance(shape, center)) < (sqrt(3.0) / 2 + band_cells) * h
    end
    refine!(tree, rule; max_level=max_level)
    balance!(tree)
    return tree
end

"""
    refine_box!(tree, lower, upper; level) -> Octree

상자 [lower, upper] (m)와 겹치는 칸을 단계 `level`까지 나눈다 (후류 같은 영역을 사용자가 지정할 때).
"""
function refine_box!(tree::Octree, lower, upper; level::Integer)
    rule = (current, key) -> begin
        h = NuriGrid3D.cell_size(current, key)
        corner = NuriGrid3D.cell_lower_corner(current, key)
        overlaps = true
        for a in 1:3
            if corner[a] >= upper[a] || corner[a] + h <= lower[a]
                overlaps = false
            end
        end
        overlaps
    end
    refine!(tree, rule; max_level=level)
    balance!(tree)
    return tree
end
