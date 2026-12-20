# 직교 배경 격자의 옥트리이다. 뿌리 칸 배열에서 시작해 칸을 8개로 나눈다.
# 칸은 (단계, i, j, k) 정수 번호로 저장하므로 좌표 반올림 오차가 없다.

"""
    OctreeKey(level, i, j, k)

옥트리 칸 번호. 단계 `level`의 칸 크기는 h = h₀ / 2^level이고,
칸의 아래 모서리는 x = origin + (i, j, k) h다 (i, j, k는 0부터).
"""
struct OctreeKey
    level::Int
    i::Int
    j::Int
    k::Int
end

Base.isless(a::OctreeKey, b::OctreeKey) = (a.level, a.k, a.j, a.i) < (b.level, b.k, b.j, b.i)

"""
    Octree(origin, root_size_m, root_dims)

뿌리 칸 `root_dims` 개 (각 변 h₀ = `root_size_m`)로 시작하는 옥트리. 처음에는 모든 뿌리 칸이 잎이다.
"""
mutable struct Octree
    origin::Point3
    root_size_m::Float64
    root_dims::NTuple{3, Int}
    leaves::Set{OctreeKey}
end

function Octree(origin, root_size_m::Real, root_dims)
    if !isfinite(root_size_m) || root_size_m <= 0
        throw(ArgumentError("root cell size must be positive, got $(root_size_m)"))
    end
    if length(root_dims) != 3 || !all(value -> isinteger(value) && value >= 1, root_dims)
        throw(ArgumentError("root dims must be positive, got $(root_dims)"))
    end
    leaves = Set{OctreeKey}()
    for k in 0:(root_dims[3] - 1)
        for j in 0:(root_dims[2] - 1)
            for i in 0:(root_dims[1] - 1)
                push!(leaves, OctreeKey(0, i, j, k))
            end
        end
    end
    return Octree(point3(origin), Float64(root_size_m), (Int(root_dims[1]), Int(root_dims[2]), Int(root_dims[3])), leaves)
end

"""
    cell_size(tree, key) -> Float64

칸의 변 길이 h = h₀ / 2^level (m).
"""
cell_size(tree::Octree, key::OctreeKey) = tree.root_size_m / 2^key.level

"""
    cell_lower_corner(tree, key) -> Point3

칸의 아래 모서리 (m).
"""
function cell_lower_corner(tree::Octree, key::OctreeKey)
    h = cell_size(tree, key)
    return (tree.origin[1] + key.i * h, tree.origin[2] + key.j * h, tree.origin[3] + key.k * h)
end

"""
    cell_center(tree, key) -> Point3

칸의 중심 (m).
"""
function cell_center(tree::Octree, key::OctreeKey)
    h = cell_size(tree, key)
    corner = cell_lower_corner(tree, key)
    return (corner[1] + h / 2, corner[2] + h / 2, corner[3] + h / 2)
end

"""
    leaf_keys(tree) -> Vector{OctreeKey}

잎 칸을 정해진 순서 (단계, k, j, i)로 정렬해 반환한다.
"""
leaf_keys(tree::Octree) = sort!(collect(tree.leaves))

function children(key::OctreeKey)
    result = OctreeKey[]
    for dk in 0:1
        for dj in 0:1
            for di in 0:1
                push!(result, OctreeKey(key.level + 1, 2 * key.i + di, 2 * key.j + dj, 2 * key.k + dk))
            end
        end
    end
    return result
end

function split_leaf!(tree::Octree, key::OctreeKey)
    delete!(tree.leaves, key)
    for child in children(key)
        push!(tree.leaves, child)
    end
    return tree
end

function index_in_bounds(tree::Octree, level::Integer, i::Integer, j::Integer, k::Integer)
    scale = 2^level
    return 0 <= i < tree.root_dims[1] * scale && 0 <= j < tree.root_dims[2] * scale && 0 <= k < tree.root_dims[3] * scale
end

"""
    containing_leaf(tree, level, i, j, k) -> Union{OctreeKey, Nothing}

단계 `level`의 칸 (i, j, k)와 같거나 그것을 담는 더 큰 잎. 그 자리가 더 잘게 나뉘었거나 영역 밖이면 `nothing`.
"""
function containing_leaf(tree::Octree, level::Integer, i::Integer, j::Integer, k::Integer)
    if !index_in_bounds(tree, level, i, j, k)
        return nothing
    end
    for coarser in level:-1:0
        shift = level - coarser
        candidate = OctreeKey(coarser, i >> shift, j >> shift, k >> shift)
        if candidate in tree.leaves
            return candidate
        end
    end
    return nothing
end

"""
    face_neighbors(tree, key, axis, side) -> Vector{OctreeKey}

칸 `key`의 면 이웃 잎. `axis` ∈ 1:3, `side` ∈ (−1, +1).
이웃이 같거나 큰 칸이면 하나, 더 잘게 나뉘었으면 그 면에 닿는 잎 여러 개, 영역 밖이면 빈 목록이다.
"""
function face_neighbors(tree::Octree, key::OctreeKey, axis::Integer, side::Integer)
    step = (axis == 1 ? side : 0, axis == 2 ? side : 0, axis == 3 ? side : 0)
    neighbor_i = key.i + step[1]
    neighbor_j = key.j + step[2]
    neighbor_k = key.k + step[3]
    if !index_in_bounds(tree, key.level, neighbor_i, neighbor_j, neighbor_k)
        return OctreeKey[]
    end
    coarse = containing_leaf(tree, key.level, neighbor_i, neighbor_j, neighbor_k)
    if coarse !== nothing
        return [coarse]
    end
    # 더 잘게 나뉜 이웃: 우리 칸 쪽 면 (side의 반대쪽)에 닿는 자손 잎을 모은다.
    result = OctreeKey[]
    pending = [OctreeKey(key.level, neighbor_i, neighbor_j, neighbor_k)]
    while !isempty(pending)
        current = pop!(pending)
        for child in children(current)
            child_index = (child.i, child.j, child.k)[axis] - 2 * (current.i, current.j, current.k)[axis]
            touches_face = side > 0 ? child_index == 0 : child_index == 1
            if !touches_face
                continue
            end
            if child in tree.leaves
                push!(result, child)
            else
                push!(pending, child)
            end
        end
    end
    return result
end

"""
    refine!(tree, should_refine; max_level) -> Octree

`should_refine(tree, key)`가 참이고 단계가 `max_level`보다 작은 잎을 나눈다. 바뀌는 잎이 없을 때까지 되풀이한다.
"""
function refine!(tree::Octree, should_refine; max_level::Integer)
    if max_level < 0
        throw(ArgumentError("max_level must be nonnegative, got $(max_level)"))
    end
    changed = true
    while changed
        changed = false
        for key in leaf_keys(tree)
            if key.level < max_level && should_refine(tree, key)
                split_leaf!(tree, key)
                changed = true
            end
        end
    end
    return tree
end

"""
    balance!(tree) -> Octree

면을 맞댄 잎의 단계 차이를 1 이하로 만든다 (2:1 균형). 해석 작업의 면 플럭스 계산을 단순하게 한다.
"""
function balance!(tree::Octree)
    changed = true
    while changed
        changed = false
        for key in leaf_keys(tree)
            if key ∉ tree.leaves
                continue
            end
            for axis in 1:3
                for side in (-1, 1)
                    for neighbor in face_neighbors(tree, key, axis, side)
                        if neighbor.level < key.level - 1
                            split_leaf!(tree, neighbor)
                            changed = true
                        end
                    end
                end
            end
        end
    end
    return tree
end
