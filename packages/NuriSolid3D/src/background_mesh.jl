# 형상을 덮는 직교 배경 격자에 Q2 요소를 놓는다 (유한 셀 방법). 요소는 옥트리의 잎이며, 필요한 곳만 8개로 나눌 수 있다.
# 요소 분류 (안, 밖, 경계)는 NuriGrid3D의 잘린 칸 적분을 쓴다.

"""
    SolidMesh

옥트리 잎마다 Q2 요소 하나를 놓은 배경 격자. 단계 ℓ 요소의 변 길이는 h / 2^ℓ다. 나누지 않으면 균일 격자다.

- `element_size_m`: 가장 큰 요소 (단계 0)의 변 길이 h. 요소마다의 크기는 `element_size(mesh, e)`다.
- `dims`: 단계 0 요소 수 (nx, ny, nz).
- `elements[e]`: 요소의 옥트리 칸 번호. `element_of`는 그 반대 사전이다.
- `state[e]`: `:inside`, `:cut`, `:outside`. `volume_fraction[e]`: 형상 안 부피 비율 θ.
- `active_elements`: θ > 0인 요소 (밖 요소는 풀이에서 뺀다).
- `nodes[:, e]`: 쓰이는 요소의 27 절점 번호 (1..`node_count`). 안 쓰는 요소는 0이다.
- `node_positions[n]`: 절점의 정수 위치. 단위는 가장 작은 요소의 변 길이의 절반이다.
- `hanging_nodes`: 걸린 절점 → (절점 번호, 가중치) 목록. 걸린 절점의 변위는 u_n = Σ w_m u_m이다 (`hanging_node_weights`).
"""
struct SolidMesh
    shape::Shape
    origin::Point3
    element_size_m::Float64
    dims::NTuple{3, Int}
    elements::Vector{OctreeKey}
    element_of::Dict{OctreeKey, Int}
    max_level::Int
    state::Vector{Symbol}
    volume_fraction::Vector{Float64}
    active_elements::Vector{Int}
    nodes::Matrix{Int}
    node_positions::Vector{NTuple{3, Int}}
    hanging_nodes::Dict{Int, Vector{Tuple{Int, Float64}}}
    node_count::Int
end

"""
    element_size(mesh, element) -> Float64

요소의 변 길이 h / 2^ℓ (m).
"""
element_size(mesh::SolidMesh, element::Integer) = mesh.element_size_m / 2^mesh.elements[element].level

# 가장 작은 요소의 변 길이 (m)
smallest_element_size(mesh::SolidMesh) = mesh.element_size_m / 2^mesh.max_level

"""
    element_nodes(mesh, element) -> Vector{Int}

쓰이는 요소의 27 절점 번호 (1..`node_count`). 요소 안 번호는 a = 1 + l₁ + 3 l₂ + 9 l₃ (lᵢ = 0, 1, 2)다.
"""
element_nodes(mesh::SolidMesh, element::Integer) = mesh.nodes[:, element]

"""
    element_lower_corner(mesh, element) -> Point3

요소의 아래 모서리 좌표 (m).
"""
function element_lower_corner(mesh::SolidMesh, element::Integer)
    key = mesh.elements[element]
    h = element_size(mesh, element)
    return (mesh.origin[1] + key.i * h, mesh.origin[2] + key.j * h, mesh.origin[3] + key.k * h)
end

"""
    reference_to_physical(mesh, element, ξ) -> Point3

x = x_corner + h (ξ + 1)/2 (성분마다).
"""
function reference_to_physical(mesh::SolidMesh, element::Integer, reference)
    corner = element_lower_corner(mesh, element)
    h = element_size(mesh, element)
    return (corner[1] + h * (reference[1] + 1) / 2,
            corner[2] + h * (reference[2] + 1) / 2,
            corner[3] + h * (reference[3] + 1) / 2)
end

"""
    physical_to_reference(mesh, element, x) -> Point3

ξ = 2 (x − x_corner)/h − 1 (성분마다). 요소 밖의 점이면 [−1, 1]을 벗어난다.
"""
function physical_to_reference(mesh::SolidMesh, element::Integer, point)
    offset = sub3(point, element_lower_corner(mesh, element))
    h = element_size(mesh, element)
    return map(value -> 2 * value / h - 1, offset)
end

"""
    element_containing(mesh, x) -> Int

점 x가 들어 있는 요소 번호. 격자 밖이면 0이다.
"""
function element_containing(mesh::SolidMesh, x)
    indices = ntuple(axis -> floor(Int, (x[axis] - mesh.origin[axis]) / mesh.element_size_m), 3)
    for level in 0:mesh.max_level
        h = mesh.element_size_m / 2^level
        if level > 0
            indices = ntuple(axis -> clamp(floor(Int, (x[axis] - mesh.origin[axis]) / h), 2 * indices[axis], 2 * indices[axis] + 1), 3)
        end
        element = get(mesh.element_of, OctreeKey(level, indices...), 0)
        if element > 0
            return element
        end
    end
    return 0
end

"""
    for_each_element_in_box(visit, mesh, lo, hi)

상자 [lo, hi]에 닿는 요소마다 visit(element)를 부른다. 격자 밖의 상자는 가장 가까운 끝 요소로 옮겨 본다.
"""
function for_each_element_in_box(visit, mesh::SolidMesh, lo, hi)
    first_index, last_index = index_range(mesh, 0, lo, hi)
    for k in first_index[3]:last_index[3], j in first_index[2]:last_index[2], i in first_index[1]:last_index[1]
        visit_elements_in_cell(visit, mesh, OctreeKey(0, i, j, k), lo, hi)
    end
    return nothing
end

function visit_elements_in_cell(visit, mesh::SolidMesh, key::OctreeKey, lo, hi)
    element = get(mesh.element_of, key, 0)
    if element > 0
        visit(element)
        return nothing
    end
    first_index, last_index = index_range(mesh, key.level + 1, lo, hi)
    for k in max(2 * key.k, first_index[3]):min(2 * key.k + 1, last_index[3]),
        j in max(2 * key.j, first_index[2]):min(2 * key.j + 1, last_index[2]),
        i in max(2 * key.i, first_index[1]):min(2 * key.i + 1, last_index[1])

        visit_elements_in_cell(visit, mesh, OctreeKey(key.level + 1, i, j, k), lo, hi)
    end
    return nothing
end

# 단계 `level`에서 상자 [lo, hi]가 지나는 칸 번호의 범위 (격자 안으로 자른다).
function index_range(mesh::SolidMesh, level, lo, hi)
    h = mesh.element_size_m / 2^level
    cell_index(x, axis) = clamp(floor(Int, (x[axis] - mesh.origin[axis]) / h), 0, mesh.dims[axis] * 2^level - 1)
    return ntuple(axis -> cell_index(lo, axis), 3), ntuple(axis -> cell_index(hi, axis), 3)
end

"""
    node_coordinates(mesh) -> Matrix{Float64}

절점의 좌표 (node_count × 3, m).
"""
function node_coordinates(mesh::SolidMesh)
    half_step = mesh.element_size_m / 2^(mesh.max_level + 1)
    return [mesh.origin[axis] + position[axis] * half_step for position in mesh.node_positions, axis in 1:3]
end

"""
    solid_mesh(shape, element_size_m; origin=bounding_box 최소점) -> SolidMesh

형상의 경계 상자를 덮는 균일 격자를 만든다. 요소 수 nᵢ = ⌈(크기ᵢ − 1e−9 h) / h⌉.
일부 요소를 나눈 격자는 `refine_elements`로 만든다.
"""
function solid_mesh(shape::Shape, element_size_m::Real; origin=nothing)
    if element_size_m <= 0
        throw(ArgumentError("element size must be positive, got $(element_size_m)"))
    end
    h = Float64(element_size_m)
    box = bounding_box(shape)
    lower = origin === nothing ? box.lo : point3(origin)
    dims = (max(1, ceil(Int, (box.hi[1] - lower[1]) / h - 1e-9)),
            max(1, ceil(Int, (box.hi[2] - lower[2]) / h - 1e-9)),
            max(1, ceil(Int, (box.hi[3] - lower[3]) / h - 1e-9)))
    return octree_mesh(shape, Octree(lower, h, dims))
end

"""
    refine_elements(mesh, elements) -> SolidMesh

고른 요소를 8개로 나눈 격자. 면을 맞댄 요소의 크기 차이가 2배를 넘지 않게 이웃도 나눈다 (`balance!`).
"""
function refine_elements(mesh::SolidMesh, elements)
    tree = Octree(mesh.origin, mesh.element_size_m, mesh.dims, Set(mesh.elements))
    chosen = Set(mesh.elements[element] for element in elements)
    refined = Octree(mesh.origin, mesh.element_size_m, mesh.dims, setdiff(tree.leaves, chosen))
    for key in chosen
        union!(refined.leaves, NuriGrid3D.children(key))
    end
    balance!(refined)
    return octree_mesh(mesh.shape, refined; previous=mesh)
end

"""
    octree_mesh(shape, tree; previous=nothing) -> SolidMesh

옥트리 잎마다 요소를 놓고 `classify_elements!`로 분류한다. `previous`에 같은 요소가 있으면 그 분류를 다시 쓴다.
"""
function octree_mesh(shape::Shape, tree::Octree; previous::Union{Nothing, SolidMesh}=nothing)
    elements = leaf_keys(tree)
    element_of = Dict(key => element for (element, key) in enumerate(elements))
    max_level = maximum(key -> key.level, elements)
    states = fill(:unknown, length(elements))
    fractions = zeros(length(elements))
    if previous !== nothing
        for (element, key) in enumerate(elements)
            old_element = get(previous.element_of, key, 0)
            if old_element > 0
                states[element] = previous.state[old_element]
                fractions[element] = previous.volume_fraction[old_element]
            end
        end
    end
    unknown = findall(==(:unknown), states)
    provisional = SolidMesh(shape, tree.origin, tree.root_size_m, tree.root_dims, elements, element_of, max_level, states, fractions,
                            Int[], zeros(Int, 0, 0), NTuple{3, Int}[], Dict{Int, Vector{Tuple{Int, Float64}}}(), 0)
    classify_elements!(provisional, unknown)
    return number_nodes(provisional)
end

# 쓰이는 요소에 절점 번호를 주고 걸린 절점을 찾는다.
function number_nodes(mesh::SolidMesh)
    active = findall(>(0), mesh.volume_fraction)
    if isempty(active)
        throw(ArgumentError("no element overlaps the shape: element size $(mesh.element_size_m) m is too large or the shape is empty"))
    end
    nodes = zeros(Int, Q2_NODE_COUNT, length(mesh.elements))
    node_of = Dict{NTuple{3, Int}, Int}()
    positions = NTuple{3, Int}[]
    for element in active
        key = mesh.elements[element]
        step = 2^(mesh.max_level - key.level)
        for local_z in 0:2, local_y in 0:2, local_x in 0:2
            position = (step * (2 * key.i + local_x), step * (2 * key.j + local_y), step * (2 * key.k + local_z))
            nodes[1 + local_x + 3 * local_y + 9 * local_z, element] = get!(node_of, position) do
                push!(positions, position)
                length(positions)
            end
        end
    end
    numbered = SolidMesh(mesh.shape, mesh.origin, mesh.element_size_m, mesh.dims, mesh.elements, mesh.element_of, mesh.max_level,
                         mesh.state, mesh.volume_fraction, active, nodes, positions, mesh.hanging_nodes, length(positions))
    merge!(numbered.hanging_nodes, hanging_node_weights(numbered))
    return numbered
end

"""
    hanging_node_weights(mesh) -> Dict{Int, Vector{Tuple{Int, Float64}}}

걸린 절점은 큰 요소의 면이나 모서리에 놓였지만 그 요소의 절점이 아닌 절점이다. 변위가 이어지려면
큰 요소의 변위를 그대로 따라야 한다:

    u_n = Σ_a N_a(ξ_n) u_a   (큰 요소의 27 절점, ξ_n은 걸린 절점의 기준 좌표).

닿은 요소 가운데 가장 큰 것을 쓴다. 그 요소의 절점이 또 걸려 있으면 그 식을 넣어 걸리지 않은 절점만 남긴다.
"""
function hanging_node_weights(mesh::SolidMesh)
    weights = Dict{Int, Vector{Tuple{Int, Float64}}}()
    if mesh.max_level == 0
        return weights
    end
    is_active = falses(length(mesh.elements))
    is_active[mesh.active_elements] .= true
    direct = Dict{Int, Vector{Tuple{Int, Float64}}}()
    for (node, position) in enumerate(mesh.node_positions)
        element = coarsest_element_without_node(mesh, is_active, position)
        if element == 0
            continue
        end
        key = mesh.elements[element]
        step = 2^(mesh.max_level - key.level)
        reference = position ./ step .- 2 .* (key.i, key.j, key.k) .- 1
        values = q2_values(reference)
        direct[node] = [(mesh.nodes[a, element], values[a]) for a in 1:Q2_NODE_COUNT if values[a] != 0]
    end
    # 큰 요소의 절점은 더 큰 요소에만 걸릴 수 있으므로 되풀이가 끝난다.
    function resolve(node)
        return get!(weights, node) do
            combined = Dict{Int, Float64}()
            for (master, weight) in direct[node]
                for (free_node, factor) in (haskey(direct, master) ? resolve(master) : ((master, 1.0),))
                    combined[free_node] = get(combined, free_node, 0.0) + weight * factor
                end
            end
            sort!([(free_node, weight) for (free_node, weight) in combined if abs(weight) > 1e-14])
        end
    end
    foreach(resolve, sort!(collect(keys(direct))))
    return weights
end

# 절점 위치에 닿은 쓰이는 요소 가운데, 그 자리에 절점이 없는 가장 큰 요소. 없으면 0.
function coarsest_element_without_node(mesh::SolidMesh, is_active, position)
    for level in 0:(mesh.max_level - 1)
        step = 2^(mesh.max_level - level)
        if all(coordinate -> coordinate % step == 0, position)
            # 이 단계와 더 작은 요소는 모두 이 자리에 절점이 있다.
            return 0
        end
        # 단계 `level` 요소의 변은 2 step이다. 위치가 요소 경계에 놓인 축은 양쪽 요소를 본다.
        lower = map(coordinate -> coordinate % (2 * step) == 0 ? coordinate ÷ (2 * step) - 1 : coordinate ÷ (2 * step), position)
        upper = map(coordinate -> coordinate ÷ (2 * step), position)
        for k in lower[3]:upper[3], j in lower[2]:upper[2], i in lower[1]:upper[1]
            element = get(mesh.element_of, OctreeKey(level, i, j, k), 0)
            if element > 0 && is_active[element]
                return element
            end
        end
    end
    return 0
end

"""
    with_cut_shape(mesh, shape) -> SolidMesh

요소와 절점은 그대로 두고 형상만 바꾼 격자. 모든 요소를 잘린 요소로 본다 (형상 밖은 가상 영역).
"""
function with_cut_shape(mesh::SolidMesh, shape::Shape)
    return SolidMesh(shape, mesh.origin, mesh.element_size_m, mesh.dims, mesh.elements, mesh.element_of, mesh.max_level,
                     fill(:cut, length(mesh.state)), mesh.volume_fraction, mesh.active_elements, mesh.nodes, mesh.node_positions,
                     mesh.hanging_nodes, mesh.node_count)
end

# 이보다 작은 형상 안 (또는 밖) 부피 비율은 없는 것으로 본다. 가상 영역의 가중치 α와 같은 크기다.
const NEGLIGIBLE_VOLUME_FRACTION = 1e-4

"""
    classify_elements!(mesh, elements)

요소마다 상태와 부피 비율 θ를 정한다. 중심의 거리로 확실히 안 (φ < −(√3/2) h) 또는 밖이면 그대로 정한다.
그 밖에는 형상 경계로 잘라 부피를 잰다 (`cut_element_volume`). 두께가 h보다 훨씬 얇은 조각도 찾는다. 똑같이 잘린 요소는 한 번만 잰다.
"""
function classify_elements!(mesh::SolidMesh, elements)
    region = shape_region(mesh)
    near_boundary = zeros(Bool, length(elements))
    Threads.@threads :greedy for index in eachindex(elements)
        element = elements[index]
        distance = signed_distance(mesh.shape, reference_to_physical(mesh, element, (0.0, 0.0, 0.0)))
        if abs(distance) > sqrt(3.0) / 2 * element_size(mesh, element)
            set_volume_fraction!(mesh, element, distance < 0 ? 1.0 : 0.0)
        else
            near_boundary[index] = true
        end
    end
    groups = equally_cut_elements(mesh, region, elements[near_boundary])
    Threads.@threads :greedy for group in groups
        volume_m3 = NuriGrid3D.volume_measure(cut_element_volume(mesh, region, group[1], DEFAULT_SUBDIVISION_DEPTH))
        for element in group
            set_volume_fraction!(mesh, element, volume_m3 / element_size(mesh, element)^3)
        end
    end
    return mesh
end

function set_volume_fraction!(mesh::SolidMesh, element::Integer, fraction::Real)
    if fraction >= 1 - NEGLIGIBLE_VOLUME_FRACTION
        mesh.state[element], mesh.volume_fraction[element] = :inside, 1.0
    elseif fraction <= NEGLIGIBLE_VOLUME_FRACTION
        mesh.state[element], mesh.volume_fraction[element] = :outside, 0.0
    else
        mesh.state[element], mesh.volume_fraction[element] = :cut, fraction
    end
    return nothing
end

# 크기와 잘린 모양이 같은 요소끼리 묶은 목록 (`NuriGrid3D.cut_signature`). 모양을 적을 수 없는 요소는 혼자 둔다.
function equally_cut_elements(mesh::SolidMesh, region::ImplicitRegion, elements)
    signatures = Vector{Union{Nothing, Vector{Int}}}(undef, length(elements))
    Threads.@threads for index in eachindex(elements)
        corner = element_lower_corner(mesh, elements[index])
        signatures[index] = NuriGrid3D.cut_signature(region, corner, element_size(mesh, elements[index]))
    end
    groups = Vector{Int}[]
    group_of = Dict{Tuple{Int, Vector{Int}}, Int}()
    for (element, signature) in zip(elements, signatures)
        number = signature === nothing ? 0 : get!(group_of, (mesh.elements[element].level, signature), length(groups) + 1)
        if number in 1:length(groups)
            push!(groups[number], element)
        else
            push!(groups, [element])
        end
    end
    return groups
end
