# 옥트리 잎 칸 위의 연속 3선형 (Q1) 유한요소 공간이다.
# 걸린 절점 (작은 칸 꼭짓점이 큰 칸 모서리·면 위에 있는 점)과 작은 조각 칸의 바깥 절점은
# 다른 절점 값의 선형 결합으로 묶는다: u_all = C u_free.

"""
    q1_shape_values(ξ) -> NTuple{8, Float64}

3선형 형상 함수 N_a(ξ) = Π_d (ξ_d 또는 1 − ξ_d). 꼭짓점 a의 오프셋 (o₁, o₂, o₃) ∈ {0, 1}³에서
o_d = 1이면 ξ_d, 0이면 1 − ξ_d를 곱한다. 꼭짓점 순서는 x가 가장 빨리 바뀐다.
"""
function q1_shape_values(xi::Point3)
    return ntuple(8) do vertex
        offset = cube_vertex_offset(vertex)
        value = 1.0
        for axis in 1:3
            value *= offset[axis] == 1 ? xi[axis] : 1.0 - xi[axis]
        end
        value
    end
end

"""
    q1_shape_gradients(ξ, h) -> NTuple{8, Point3}

실제 좌표 기울기 ∇N_a = (1/h) ∂N_a/∂ξ (1/m).
"""
function q1_shape_gradients(xi::Point3, h::Float64)
    return ntuple(8) do vertex
        offset = cube_vertex_offset(vertex)
        factors = ntuple(axis -> offset[axis] == 1 ? xi[axis] : 1.0 - xi[axis], 3)
        derivatives = ntuple(axis -> offset[axis] == 1 ? 1.0 : -1.0, 3)
        gx = derivatives[1] * factors[2] * factors[3] / h
        gy = factors[1] * derivatives[2] * factors[3] / h
        gz = factors[1] * factors[2] * derivatives[3] / h
        (gx, gy, gz)
    end
end

"""
    Q1Space

잘린 칸 위의 Q1 공간.

- `tree`, `shape`: 옥트리와 형상.
- `elements`: 형상과 겹치는 잎 칸 (활성 요소). `element_corners`, `element_sizes`: 아래 모서리와 변 (m).
- `quadratures`: 요소마다 `ElementQuadrature`. `volume_fractions`: θ = |Ω ∩ K| / h³.
- `element_nodes`: 8 × 요소 수, 꼭짓점의 절점 번호.
- `node_positions`: 절점 위치 (m).
- `constraint`: 희소 행렬 C (전체 절점 수 × 자유 절점 수). u_all = C u_free.
- `free_nodes`: 자유 절점의 전체 번호.
- `hanging_count`, `extrapolated_count`: 걸린 절점과 바깥 절점 (작은 조각 칸) 수.
- `aggregation_threshold`: θ가 이보다 작은 요소의 바깥 절점을 묶는다.
"""
struct Q1Space{S <: Shape}
    tree::Octree
    shape::S
    elements::Vector{OctreeKey}
    element_corners::Vector{Point3}
    element_sizes::Vector{Float64}
    quadratures::Vector{ElementQuadrature}
    volume_fractions::Vector{Float64}
    element_nodes::Matrix{Int}
    node_positions::Vector{Point3}
    constraint::SparseMatrixCSC{Float64, Int}
    free_nodes::Vector{Int}
    hanging_count::Int
    extrapolated_count::Int
    aggregation_threshold::Float64
    finest_level::Int
    element_index::Dict{OctreeKey, Int}
end

free_count(space::Q1Space) = size(space.constraint, 2)
node_count(space::Q1Space) = size(space.constraint, 1)
element_count(space::Q1Space) = length(space.elements)

"""
    Q1Space(shape, tree; subdivisions=1, aggregation_threshold=0.25, surface_partitions=Shape[])

`surface_partitions`는 경계 조건 영역 도형이다. 경계 적분 삼각형을 이 영역의 안과 밖으로 잘라
영역 경계가 칸 가운데를 지나도 경계 조건 넓이가 정확하게 한다 (`Q1Space(problem, tree)`가 자동으로 넣는다).

1. 잎 칸마다 `element_quadrature`로 적분점을 만들고 |Ω ∩ K| > 0인 칸을 활성 요소로 한다.
2. 절점 번호: 꼭짓점의 가장 고운 단계 정수 좌표로 같은 점을 하나로 묶는다.
3. 걸린 절점: 절점을 둘러싼 활성 잎 가운데 그 절점을 꼭짓점으로 갖지 않는 칸이 있으면,
   가장 큰 그런 칸의 3선형 보간 u(x_n) = Σ N_a(ξ_n) u_a로 묶는다 (칸 사이 연속성).
4. 작은 조각 칸 합치기 (AgFEM): θ ≥ 문턱인 요소의 꼭짓점이 아닌 절점은
   `NuriGrid3D.aggregate_small_cells`가 정한 뿌리 요소의 다항식을 연장해 u(x_n) = Σ N_a^{root}(ξ_n) u_a로 묶는다.
   작은 조각의 강성이 0에 가까워 행렬이 나빠지는 것을 막는다.
   연장한 묶음이 자기에게 돌아오면 (걸린 절점이 작은 조각 칸에 기대고, 그 칸이 다시 그 절점에 기댈 때) 그 절점은 자유로 둔다.
5. 묶음을 자유 절점에 닿을 때까지 이어 C를 만든다.
"""
function Q1Space(shape::Shape, tree::Octree; subdivisions::Integer=1, aggregation_threshold::Real=0.25,
                 surface_partitions::Vector{<:Shape}=Shape[])
    shape = accelerate_shape(shape)
    leaves = leaf_keys(tree)
    leaf_index = Dict{OctreeKey, Int}()
    for (leaf_number, key) in enumerate(leaves)
        leaf_index[key] = leaf_number
    end
    leaf_fractions = zeros(length(leaves))
    leaf_states = fill(:outside, length(leaves))
    elements = OctreeKey[]
    corners = Point3[]
    sizes = Float64[]
    quadratures = ElementQuadrature[]
    fractions = Float64[]
    element_leaf = Int[]
    region = ImplicitRegion(shape)
    partitions = ImplicitRegion[ImplicitRegion(partition) for partition in surface_partitions]
    # 칸마다 따로 구할 수 있으므로 스레드로 나눈다.
    leaf_quadratures = Vector{ElementQuadrature}(undef, length(leaves))
    Threads.@threads for leaf_number in eachindex(leaves)
        key = leaves[leaf_number]
        leaf_quadratures[leaf_number] = element_quadrature(region, cell_lower_corner(tree, key), cell_size(tree, key);
                                                           subdivisions=subdivisions, partitions=partitions, box_gauss=2)
    end
    for (leaf_number, key) in enumerate(leaves)
        h = cell_size(tree, key)
        corner = cell_lower_corner(tree, key)
        quadrature = leaf_quadratures[leaf_number]
        volume = volume_measure(quadrature)
        if volume <= 0
            continue
        end
        fraction = min(1.0, volume / h^3)
        leaf_fractions[leaf_number] = fraction
        leaf_states[leaf_number] = fraction >= 1.0 - 1e-12 ? :inside : :cut
        push!(elements, key)
        push!(corners, corner)
        push!(sizes, h)
        push!(quadratures, quadrature)
        push!(fractions, fraction)
        push!(element_leaf, leaf_number)
    end
    if isempty(elements)
        throw(ArgumentError("the shape does not overlap any octree cell"))
    end
    finest_level = maximum(key.level for key in leaves)
    element_index = Dict{OctreeKey, Int}()
    for (element_number, key) in enumerate(elements)
        element_index[key] = element_number
    end

    # 절점 번호 (가장 고운 단계 정수 좌표)
    node_number = Dict{NTuple{3, Int}, Int}()
    node_integer = NTuple{3, Int}[]
    element_nodes = zeros(Int, 8, length(elements))
    for (element_number, key) in enumerate(elements)
        scale = 2^(finest_level - key.level)
        for vertex in 1:8
            offset = cube_vertex_offset(vertex)
            integer_point = ((key.i + offset[1]) * scale, (key.j + offset[2]) * scale, (key.k + offset[3]) * scale)
            number = get(node_number, integer_point, 0)
            if number == 0
                push!(node_integer, integer_point)
                number = length(node_integer)
                node_number[integer_point] = number
            end
            element_nodes[vertex, element_number] = number
        end
    end
    finest_h = tree.root_size_m / 2^finest_level
    node_positions = [(tree.origin[1] + p[1] * finest_h, tree.origin[2] + p[2] * finest_h, tree.origin[3] + p[3] * finest_h)
                      for p in node_integer]

    # 묶음: 절점 → [(주 절점, 가중치)]
    constraints = Dict{Int, Vector{Tuple{Int, Float64}}}()
    hanging_count = 0
    for (number, integer_point) in enumerate(node_integer)
        master_element = coarsest_non_vertex_element(tree, element_index, integer_point, finest_level)
        if master_element != 0
            constraints[number] = interpolation_weights(element_nodes, corners, sizes, master_element,
                                                        node_positions[number])
            hanging_count += 1
        end
    end

    # 작은 조각 칸 합치기
    roots = NuriGrid3D.aggregate_small_cells(tree, leaves, leaf_index, leaf_states, leaf_fractions,
                                             Float64(aggregation_threshold))
    supported = falses(length(node_integer))
    for element_number in eachindex(elements)
        if fractions[element_number] >= aggregation_threshold
            for vertex in 1:8
                supported[element_nodes[vertex, element_number]] = true
            end
        end
    end
    extrapolated_count = 0
    for element_number in eachindex(elements)
        if fractions[element_number] >= aggregation_threshold
            continue
        end
        root_leaf = roots[element_leaf[element_number]]
        if root_leaf == 0
            continue
        end
        root_element = element_index[leaves[root_leaf]]
        for vertex in 1:8
            number = element_nodes[vertex, element_number]
            if supported[number] || haskey(constraints, number)
                continue
            end
            weights = interpolation_weights(element_nodes, corners, sizes, root_element, node_positions[number])
            # 뿌리의 꼭짓점이 이 절점에 걸려 있으면 묶음이 돌고 돈다. 그런 절점은 자유로 둔다.
            if depends_on(number, weights, constraints)
                continue
            end
            constraints[number] = weights
            extrapolated_count += 1
        end
    end

    constraint, free_nodes = build_constraint_matrix(length(node_integer), constraints)
    return Q1Space(tree, shape, elements, corners, sizes, quadratures, fractions, element_nodes, node_positions,
                   constraint, free_nodes, hanging_count, extrapolated_count, Float64(aggregation_threshold),
                   finest_level, element_index)
end

# 절점을 둘러싼 8개 가장 고운 칸 자리의 활성 잎 가운데, 그 절점을 꼭짓점으로 갖지 않는 가장 큰 잎 (없으면 0).
function coarsest_non_vertex_element(tree::Octree, element_index, integer_point, finest_level)
    best_element = 0
    best_level = typemax(Int)
    for dz in (-1, 0)
        for dy in (-1, 0)
            for dx in (-1, 0)
                leaf = containing_leaf(tree, finest_level, integer_point[1] + dx, integer_point[2] + dy,
                                       integer_point[3] + dz)
                if leaf === nothing
                    continue
                end
                element_number = get(element_index, leaf, 0)
                if element_number == 0
                    continue
                end
                scale = 2^(finest_level - leaf.level)
                is_vertex = integer_point[1] % scale == 0 && integer_point[2] % scale == 0 && integer_point[3] % scale == 0
                if !is_vertex && leaf.level < best_level
                    best_level = leaf.level
                    best_element = element_number
                end
            end
        end
    end
    return best_element
end

# 요소의 3선형 보간 (또는 연장) 가중치: u(x) = Σ N_a(ξ) u_a, ξ = (x − 모서리) / h.
function interpolation_weights(element_nodes, corners, sizes, element_number, position)
    h = sizes[element_number]
    corner = corners[element_number]
    xi = scale3(sub3(position, corner), 1 / h)
    values = q1_shape_values(xi)
    weights = Tuple{Int, Float64}[]
    for vertex in 1:8
        if abs(values[vertex]) > 1e-14
            push!(weights, (element_nodes[vertex, element_number], values[vertex]))
        end
    end
    return weights
end

# 주 절점들의 묶음을 따라가면 절점 `number`에 닿는가.
function depends_on(number::Int, weights, constraints)
    waiting = [master for (master, _) in weights]
    seen = Set(waiting)
    while !isempty(waiting)
        node = pop!(waiting)
        if node == number
            return true
        end
        for (master, _) in get(constraints, node, Tuple{Int, Float64}[])
            if master ∉ seen
                push!(seen, master)
                push!(waiting, master)
            end
        end
    end
    return false
end

# 묶음을 자유 절점까지 펼쳐 C를 만든다. 돌고 도는 묶음은 `depends_on`이 미리 막으므로 끝난다.
function build_constraint_matrix(total_nodes::Int, constraints::Dict{Int, Vector{Tuple{Int, Float64}}})
    free_nodes = [number for number in 1:total_nodes if !haskey(constraints, number)]
    free_position = zeros(Int, total_nodes)
    for (position, number) in enumerate(free_nodes)
        free_position[number] = position
    end
    resolved = Dict{Int, Dict{Int, Float64}}()
    rows = Int[]
    columns = Int[]
    values = Float64[]
    for number in 1:total_nodes
        if free_position[number] != 0
            push!(rows, number)
            push!(columns, free_position[number])
            push!(values, 1.0)
        else
            expansion = expand_constraint(number, constraints, free_position, resolved, 0)
            for (free_number, weight) in expansion
                push!(rows, number)
                push!(columns, free_position[free_number])
                push!(values, weight)
            end
        end
    end
    constraint = sparse(rows, columns, values, total_nodes, length(free_nodes))
    return constraint, free_nodes
end

function expand_constraint(number, constraints, free_position, resolved, depth)
    if depth > 64
        throw(ErrorException("constraint chain too deep at node $(number) (cyclic constraints?)"))
    end
    if haskey(resolved, number)
        return resolved[number]
    end
    expansion = Dict{Int, Float64}()
    for (master, weight) in constraints[number]
        if free_position[master] != 0
            expansion[master] = get(expansion, master, 0.0) + weight
        else
            for (free_number, inner_weight) in expand_constraint(master, constraints, free_position, resolved, depth + 1)
                expansion[free_number] = get(expansion, free_number, 0.0) + weight * inner_weight
            end
        end
    end
    resolved[number] = expansion
    return expansion
end

"""
    element_values(space, all_values, element_number) -> NTuple{8, Float64}

요소 꼭짓점 8개의 절점 값.
"""
function element_values(space::Q1Space, all_values::AbstractVector, element_number::Integer)
    return ntuple(vertex -> all_values[space.element_nodes[vertex, element_number]], 8)
end

"""
    locate_element(space, x) -> Int

점 x를 담는 활성 요소 번호 (없으면 0).
"""
function locate_element(space::Q1Space, x)
    tree = space.tree
    finest_h = tree.root_size_m / 2^space.finest_level
    integer_point = ntuple(axis -> floor(Int, (x[axis] - tree.origin[axis]) / finest_h), 3)
    leaf = containing_leaf(tree, space.finest_level, integer_point[1], integer_point[2], integer_point[3])
    if leaf === nothing
        return 0
    end
    return get(space.element_index, leaf, 0)
end

"""
    evaluate_field(space, all_values, x) -> (u, ∇u)

절점 값 `all_values` (전체 절점)인 Q1 함수의 점 x에서의 값과 기울기. x가 활성 요소 밖이면 `nothing`.
"""
function evaluate_field(space::Q1Space, all_values::AbstractVector, x)
    element_number = locate_element(space, x)
    if element_number == 0
        return nothing
    end
    h = space.element_sizes[element_number]
    xi = scale3(sub3(point3(x), space.element_corners[element_number]), 1 / h)
    values = q1_shape_values(xi)
    gradients = q1_shape_gradients(xi, h)
    nodal = element_values(space, all_values, element_number)
    u = 0.0
    gradient = (0.0, 0.0, 0.0)
    for vertex in 1:8
        u += values[vertex] * nodal[vertex]
        gradient = add3(gradient, scale3(gradients[vertex], nodal[vertex]))
    end
    return u, gradient
end
