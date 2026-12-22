# 형상을 덮는 균일 직교 배경 격자에 Q2 요소를 놓는다 (유한 셀 방법).
# 요소 분류 (안, 밖, 경계)는 NuriGrid3D의 잘린 칸 도구를 그대로 쓴다.

"""
    SolidMesh

변 길이 h인 정육면체 요소 nx × ny × nz개의 배경 격자.

- 요소 번호 e = 1 + eₓ + nx (e_y + ny e_z) (eᵢ는 0부터).
- 격자 절점 (2nx+1)(2ny+1)(2nz+1)개 가운데 쓰이는 요소에 닿는 절점만 번호 1..`node_count`를 받는다.
- `state[e]`: `:inside`, `:cut`, `:outside`. `volume_fraction[e]`: 형상 안 부피 비율 θ.
- `active_elements`: θ > 0인 요소 (밖 요소는 풀이에서 뺀다).
"""
struct SolidMesh
    shape::Shape
    origin::Point3
    element_size_m::Float64
    dims::NTuple{3, Int}
    state::Vector{Symbol}
    volume_fraction::Vector{Float64}
    active_elements::Vector{Int}
    grid_node_to_node::Vector{Int}
    node_count::Int
end

element_number(dims, ex, ey, ez) = 1 + ex + dims[1] * (ey + dims[2] * ez)

function element_indices(mesh::SolidMesh, element::Integer)
    zero_based = element - 1
    ex = zero_based % mesh.dims[1]
    ey = (zero_based ÷ mesh.dims[1]) % mesh.dims[2]
    ez = zero_based ÷ (mesh.dims[1] * mesh.dims[2])
    return ex, ey, ez
end

grid_node_number(dims, gx, gy, gz) = 1 + gx + (2 * dims[1] + 1) * (gy + (2 * dims[2] + 1) * gz)

"""
    element_grid_nodes(mesh, element) -> Vector{Int}

요소의 27 격자 절점 번호. 요소 안 번호 a = 1 + l₁ + 3 l₂ + 9 l₃의 격자 위치는 (2eₓ + l₁, 2e_y + l₂, 2e_z + l₃)다.
"""
function element_grid_nodes(mesh::SolidMesh, element::Integer)
    ex, ey, ez = element_indices(mesh, element)
    nodes = Vector{Int}(undef, Q2_NODE_COUNT)
    for local_z in 0:2
        for local_y in 0:2
            for local_x in 0:2
                a = 1 + local_x + 3 * local_y + 9 * local_z
                nodes[a] = grid_node_number(mesh.dims, 2 * ex + local_x, 2 * ey + local_y, 2 * ez + local_z)
            end
        end
    end
    return nodes
end

"""
    element_nodes(mesh, element) -> Vector{Int}

요소의 27 절점 번호 (1..`node_count`).
"""
function element_nodes(mesh::SolidMesh, element::Integer)
    return [mesh.grid_node_to_node[grid_node] for grid_node in element_grid_nodes(mesh, element)]
end

"""
    element_lower_corner(mesh, element) -> Point3

요소의 아래 모서리 좌표 (m).
"""
function element_lower_corner(mesh::SolidMesh, element::Integer)
    ex, ey, ez = element_indices(mesh, element)
    h = mesh.element_size_m
    return (mesh.origin[1] + ex * h, mesh.origin[2] + ey * h, mesh.origin[3] + ez * h)
end

"""
    reference_to_physical(mesh, element, ξ) -> Point3

x = x_corner + h (ξ + 1)/2 (성분마다).
"""
function reference_to_physical(mesh::SolidMesh, element::Integer, reference)
    corner = element_lower_corner(mesh, element)
    h = mesh.element_size_m
    return (corner[1] + h * (reference[1] + 1) / 2,
            corner[2] + h * (reference[2] + 1) / 2,
            corner[3] + h * (reference[3] + 1) / 2)
end

"""
    node_coordinates(mesh) -> Matrix{Float64}

쓰이는 절점의 좌표 (node_count × 3, m).
"""
function node_coordinates(mesh::SolidMesh)
    coordinates = zeros(mesh.node_count, 3)
    half_step = mesh.element_size_m / 2
    nodes_x = 2 * mesh.dims[1] + 1
    nodes_y = 2 * mesh.dims[2] + 1
    for (grid_node, node) in enumerate(mesh.grid_node_to_node)
        if node == 0
            continue
        end
        zero_based = grid_node - 1
        gx = zero_based % nodes_x
        gy = (zero_based ÷ nodes_x) % nodes_y
        gz = zero_based ÷ (nodes_x * nodes_y)
        coordinates[node, 1] = mesh.origin[1] + gx * half_step
        coordinates[node, 2] = mesh.origin[2] + gy * half_step
        coordinates[node, 3] = mesh.origin[3] + gz * half_step
    end
    return coordinates
end

"""
    solid_mesh(shape, element_size_m; origin=bounding_box 최소점, samples_per_axis=8) -> SolidMesh

형상의 경계 상자를 덮는 균일 격자를 만든다. 요소 수 nᵢ = ⌈(크기ᵢ − 1e−9 h) / h⌉.
분류와 부피 비율은 `NuriGrid3D.cut_cell_grid` (단계 0 칸 = 요소)로 계산하고, 표본이 놓친 얇은 조각은 `refine_thin_cuts!`로 찾는다.
"""
function solid_mesh(shape::Shape, element_size_m::Real; origin=nothing, samples_per_axis::Integer=8)
    if element_size_m <= 0
        throw(ArgumentError("element size must be positive, got $(element_size_m)"))
    end
    h = Float64(element_size_m)
    box = bounding_box(shape)
    lower = origin === nothing ? box.lo : point3(origin)
    dims = (max(1, ceil(Int, (box.hi[1] - lower[1]) / h - 1e-9)),
            max(1, ceil(Int, (box.hi[2] - lower[2]) / h - 1e-9)),
            max(1, ceil(Int, (box.hi[3] - lower[3]) / h - 1e-9)))
    tree = Octree(lower, h, dims)
    cut_grid = cut_cell_grid(shape, tree; samples_per_axis=samples_per_axis, aggregation_threshold=0.0)
    element_total = dims[1] * dims[2] * dims[3]
    states = fill(:outside, element_total)
    fractions = zeros(element_total)
    for (cell_number, key) in enumerate(cut_grid.cells)
        element = element_number(dims, key.i, key.j, key.k)
        states[element] = cut_grid.state[cell_number]
        fractions[element] = cut_grid.volume_fraction[cell_number]
    end
    refine_thin_cuts!(states, fractions, shape, lower, h, dims)
    active = [element for element in 1:element_total if fractions[element] > 0]
    if isempty(active)
        throw(ArgumentError("no element overlaps the shape: element size $(h) m is too large or the shape is empty"))
    end
    grid_node_total = (2 * dims[1] + 1) * (2 * dims[2] + 1) * (2 * dims[3] + 1)
    grid_node_to_node = zeros(Int, grid_node_total)
    provisional = SolidMesh(shape, lower, h, dims, states, fractions, active, grid_node_to_node, 0)
    node_count = 0
    for element in active
        for grid_node in element_grid_nodes(provisional, element)
            if grid_node_to_node[grid_node] == 0
                node_count += 1
                grid_node_to_node[grid_node] = node_count
            end
        end
    end
    return SolidMesh(shape, lower, h, dims, states, fractions, active, grid_node_to_node, node_count)
end

# 이보다 작은 형상 안 (또는 밖) 부피 비율은 없는 것으로 본다. 가상 영역의 가중치 α와 같은 크기다.
const NEGLIGIBLE_VOLUME_FRACTION = 1e-4

"""
    refine_thin_cuts!(states, fractions, shape, origin, h, dims)

표본점 (축마다 8개)은 두께가 h/16보다 얇은 조각을 놓친다. 표본이 모두 밖 (안)인데 경계가 지날 수 있는 요소는
부피를 적분 규칙으로 다시 재고, 조각이 있으면 경계 요소로 바꾼다. 놓치면 그만큼 재료가 빠지거나 더해진다.
"""
function refine_thin_cuts!(states, fractions, shape::Shape, origin::Point3, h::Float64, dims)
    probe = SolidMesh(shape, origin, h, dims, fill(:cut, length(states)), fractions, Int[], Int[], 0)
    region = shape_region(probe)
    half_diagonal_m = sqrt(3.0) / 2 * h
    for element in eachindex(states)
        if states[element] == :cut || abs(signed_distance(shape, reference_to_physical(probe, element, (0.0, 0.0, 0.0)))) > half_diagonal_m
            continue
        end
        fraction = sum(physical_quadrature(probe, element; region=region).weights_m3; init=0.0) / h^3
        if fraction > NEGLIGIBLE_VOLUME_FRACTION && fraction < 1 - NEGLIGIBLE_VOLUME_FRACTION
            states[element] = :cut
            fractions[element] = fraction
        end
    end
    return states
end
