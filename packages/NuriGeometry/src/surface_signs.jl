# 닫힌 삼각형 표면에서 점이 안인지 밖인지를 가장 가까운 점의 법선으로 정한다 (Baerentzen–Aanaes 2005).
# 가장 가까운 점은 거리를 구할 때 이미 찾았으므로 감김수를 따로 더하지 않는다.

"""
    SurfaceNormals

삼각형마다 바깥 단위 법선 (`face`), 모서리 ab, bc, ca의 법선 (`edge`, 두 삼각형 법선의 합),
꼭짓점마다 삼각형의 각으로 가중한 법선의 합 (`vertex`). 길이는 맞추지 않는다 (부호만 쓴다).
"""
struct SurfaceNormals
    face::Vector{Point3}
    edge::Vector{NTuple{3, Point3}}
    vertex::Vector{Point3}
end

# 꼭짓점 b, c를 잇는 삼각형의 a에서의 각 (rad)
corner_angle(a::Point3, b::Point3, c::Point3) = atan(norm3(cross3(sub3(b, a), sub3(c, a))), dot3(sub3(b, a), sub3(c, a)))

# 법선으로 부호를 정할 수 있으면 `SurfaceNormals`, 아니면 `nothing`.
# 모서리마다 삼각형 두 개가 서로 반대 방향으로 지나고, 꼭짓점마다 삼각형이 한 바퀴로 이어지고, 넓이가 0인 삼각형이 없어야 한다.
function surface_normals(vertices::Vector{Point3}, triangles::Vector{NTuple{3, Int}})
    owner = Dict{Tuple{Int, Int}, Int}()
    face = Vector{Point3}(undef, length(triangles))
    vertex = fill((0.0, 0.0, 0.0), length(vertices))
    for (number, triangle) in enumerate(triangles)
        a, b, c = vertices[triangle[1]], vertices[triangle[2]], vertices[triangle[3]]
        normal = cross3(sub3(b, a), sub3(c, a))
        longest = max(norm3(sub3(b, a)), norm3(sub3(c, b)), norm3(sub3(a, c)))
        if norm3(normal) <= 1e-12 * longest^2
            return nothing
        end
        face[number] = scale3(normal, 1 / norm3(normal))
        for k in 1:3
            edge = (triangle[k], triangle[mod1(k + 1, 3)])
            if haskey(owner, edge)
                return nothing
            end
            owner[edge] = number
            angle = corner_angle(vertices[triangle[k]], vertices[triangle[mod1(k + 1, 3)]], vertices[triangle[mod1(k + 2, 3)]])
            vertex[triangle[k]] = add3(vertex[triangle[k]], scale3(face[number], angle))
        end
    end
    if !all(edge -> haskey(owner, (edge[2], edge[1])), keys(owner))
        return nothing
    end
    if !has_one_fan_per_vertex(triangles, owner, length(vertices))
        return nothing
    end
    edge = [ntuple(k -> add3(face[number], face[owner[(triangle[mod1(k + 1, 3)], triangle[k])]]), 3)
            for (number, triangle) in enumerate(triangles)]
    return SurfaceNormals(face, edge, vertex)
end

# 꼭짓점마다 둘레의 삼각형이 모서리를 거쳐 한 바퀴로 이어지는지. 두 껍데기가 꼭짓점 하나만 함께 쓰면 거짓이다.
# `owner`는 방향이 있는 모서리 (a, b)를 가진 삼각형의 번호다.
function has_one_fan_per_vertex(triangles, owner, vertex_count::Int)
    around = zeros(Int, vertex_count)
    for triangle in triangles, vertex in triangle
        around[vertex] += 1
    end
    is_visited = falses(vertex_count)
    for triangle in triangles, k in 1:3
        vertex = triangle[k]
        if is_visited[vertex]
            continue
        end
        is_visited[vertex] = true
        start = triangle[mod1(k + 1, 3)]
        neighbor = start
        visited = 0
        while true
            # 삼각형 (vertex, neighbor, third)에서 모서리 (vertex, third)를 넘어 다음 삼각형으로 간다.
            current = triangles[owner[(vertex, neighbor)]]
            neighbor = current[mod1(findfirst(==(vertex), current) + 2, 3)]
            visited += 1
            if neighbor == start
                break
            end
        end
        if visited != around[vertex]
            return false
        end
    end
    return true
end

# 두 점이 이 비율 × 표면 상자의 가장 긴 변보다 가까우면 닿은 것으로 본다.
const CONTACT_FRACTION = 1e-10

# 가장 가까운 점의 법선은 표면이 스스로 만나지 않고, 껍데기 바로 안쪽의 감김수가 1일 때만 안팎을 안다.
# 서로 만나지 않는 껍데기는 바로 안쪽의 감김수가 어디서나 같으므로 껍데기마다 한 곳만 보면 된다.
function encloses_once(tree::TriangleTree, vertices, triangles, normals::SurfaceNormals)
    contact_m = CONTACT_FRACTION * maximum(tree.nodes[1].hi .- tree.nodes[1].lo)
    for number in shell_representatives(vertices, triangles)
        a, b, c = (vertices[index] for index in triangles[number])
        size_m = sqrt(norm3(cross3(sub3(b, a), sub3(c, a))))
        inner = add3(centroid_of(a, b, c), scale3(normals.face[number], -1e-6 * size_m))
        if abs(solid_angle_of_node(tree, vertices, triangles, inner, 1) / (4 * pi) - 1) >= 0.5
            return false
        end
    end
    meets = fill(false, length(triangles))
    Threads.@threads for number in eachindex(triangles)
        meets[number] = meets_other_triangle(tree, vertices, triangles, normals, number, contact_m)
    end
    return !any(meets)
end

centroid_of(a::Point3, b::Point3, c::Point3) = scale3(add3(add3(a, b), c), 1 / 3)

# 이어진 껍데기마다 삼각형 번호 하나. 꼭짓점마다 삼각형이 한 바퀴이므로 꼭짓점으로 이어지면 모서리로도 이어진다.
function shell_representatives(vertices, triangles)
    parent = collect(eachindex(vertices))
    function root_of(vertex)
        while parent[vertex] != vertex
            parent[vertex] = parent[parent[vertex]]
            vertex = parent[vertex]
        end
        return vertex
    end
    for (a, b, c) in triangles
        parent[root_of(b)] = root_of(a)
        parent[root_of(c)] = root_of(a)
    end
    representative = Dict{Int, Int}()
    for (number, triangle) in enumerate(triangles)
        get!(representative, root_of(triangle[1]), number)
    end
    return values(representative)
end

# 삼각형 `number`의 변이나 가운데 점이, 그 꼭짓점을 함께 쓰지 않는 다른 삼각형과 만나는지.
# 두 삼각형이 만나면 한쪽의 변이 다른 쪽을 지나거나 두 삼각형이 같은 자리에 있다. 변은 한 번만 본다 (반대 방향은 이웃이 본다).
function meets_other_triangle(tree::TriangleTree, vertices, triangles, normals::SurfaceNormals, number::Int, contact_m)
    triangle = triangles[number]
    for k in 1:3
        first, second = triangle[k], triangle[mod1(k + 1, 3)]
        if first < second && segment_meets_surface(tree, vertices, triangles, normals, vertices[first], vertices[second],
                                                   (first, second), contact_m)
            return true
        end
    end
    middle = centroid_of(vertices[triangle[1]], vertices[triangle[2]], vertices[triangle[3]])
    return segment_meets_surface(tree, vertices, triangles, normals, middle, middle, triangle, contact_m)
end

# 선분 pq가 `own_vertices`를 쓰지 않는 삼각형과 만나는지
function segment_meets_surface(tree::TriangleTree, vertices, triangles, normals::SurfaceNormals, p::Point3, q::Point3,
                               own_vertices, contact_m, node_index::Int=1)
    node = tree.nodes[node_index]
    lo = min.(p, q) .- contact_m
    hi = max.(p, q) .+ contact_m
    if any(node.lo .> hi) || any(node.hi .< lo)
        return false
    end
    if node.first_child != 0
        return segment_meets_surface(tree, vertices, triangles, normals, p, q, own_vertices, contact_m, node.first_child) ||
               segment_meets_surface(tree, vertices, triangles, normals, p, q, own_vertices, contact_m, node.second_child)
    end
    for item in node.first_item:node.last_item
        number = tree.order[item]
        triangle = triangles[number]
        if any(in(own_vertices), triangle)
            continue
        end
        corners = (vertices[triangle[1]], vertices[triangle[2]], vertices[triangle[3]])
        if segment_meets_triangle(p, q, corners, normals.face[number], contact_m)
            return true
        end
    end
    return false
end

# 선분 pq와 삼각형이 만나는지. 같은 평면에 있으면 안쪽끼리 겹칠 때만, 아니면 `contact_m` 안에서 닿기만 해도 참이다.
function segment_meets_triangle(p::Point3, q::Point3, corners::NTuple{3, Point3}, normal::Point3, contact_m)
    height_p = dot3(normal, sub3(p, corners[1]))
    height_q = dot3(normal, sub3(q, corners[1]))
    if min(height_p, height_q) > contact_m || max(height_p, height_q) < -contact_m
        return false
    end
    is_coplanar = max(abs(height_p), abs(height_q)) <= contact_m
    if !is_coplanar
        fraction = clamp(height_p / (height_p - height_q), 0.0, 1.0)
        p = q = add3(p, scale3(sub3(q, p), fraction))
    end
    # 삼각형의 변마다 바깥쪽 거리: 선분 전체가 한 변의 바깥에 있으면 만나지 않는다.
    allowed_m = is_coplanar ? -contact_m : contact_m
    for k in 1:3
        side = sub3(corners[mod1(k + 1, 3)], corners[k])
        outward = scale3(cross3(side, normal), 1 / norm3(side))
        if min(dot3(outward, sub3(p, corners[k])), dot3(outward, sub3(q, corners[k]))) >= allowed_m
            return false
        end
    end
    # 삼각형 전체가 선분의 한쪽에 있어도 만나지 않는다.
    direction = sub3(q, p)
    if norm3(direction) > contact_m
        across = scale3(cross3(direction, normal), 1 / norm3(direction))
        distances = map(corner -> dot3(across, sub3(corner, p)), corners)
        return minimum(distances) < -contact_m && maximum(distances) > contact_m
    end
    return true
end

# 삼각형 `number` 위의 가장 가까운 점이 놓인 자리 (안쪽, 모서리, 꼭짓점)의 법선
function normal_at_closest(normals::SurfaceNormals, triangles, number::Int, feature::Int)
    if feature == 0
        return normals.face[number]
    elseif feature <= 3
        return normals.vertex[triangles[number][feature]]
    end
    return normals.edge[number][feature - 3]
end
