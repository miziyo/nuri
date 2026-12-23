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
# 모서리마다 삼각형 두 개가 서로 반대 방향으로 지나고 넓이가 0인 삼각형이 없어야 한다.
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
    edge = [ntuple(k -> add3(face[number], face[owner[(triangle[mod1(k + 1, 3)], triangle[k])]]), 3)
            for (number, triangle) in enumerate(triangles)]
    return SurfaceNormals(face, edge, vertex)
end

# 껍데기 하나는 삼각형을 이만큼만 골라 겹침을 본다. 껍데기가 여럿이고 삼각형이 `MAX_CHECKED_TRIANGLES`보다 많으면 감김수를 쓴다.
const CHECKED_TRIANGLES_PER_SHELL = 300
const MAX_CHECKED_TRIANGLES = 50_000

# 표면이 스스로 겹치면 (겹친 껍데기 두 개 등) 가장 가까운 점의 법선은 안팎을 모른다.
# 삼각형의 가운데 바로 안쪽에서 감김수가 1인지 본다. 껍데기가 여럿이면 모든 삼각형을 본다.
function encloses_once(tree::TriangleTree, vertices, triangles, normals::SurfaceNormals)
    count = length(triangles)
    if is_single_shell(vertices, triangles)
        checked = 1:max(1, count ÷ CHECKED_TRIANGLES_PER_SHELL):count
    elseif count <= MAX_CHECKED_TRIANGLES
        checked = 1:count
    else
        return false
    end
    is_once = fill(true, count)
    Threads.@threads for number in checked
        a, b, c = (vertices[index] for index in triangles[number])
        size_m = sqrt(norm3(cross3(sub3(b, a), sub3(c, a))))
        inner = add3(scale3(add3(add3(a, b), c), 1 / 3), scale3(normals.face[number], -1e-6 * size_m))
        is_once[number] = abs(solid_angle_of_node(tree, vertices, triangles, inner, 1) / (4 * pi) - 1) < 0.5
    end
    return all(is_once)
end

# 모든 삼각형이 꼭짓점을 거쳐 이어져 있는지
function is_single_shell(vertices, triangles)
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
    shell = root_of(triangles[1][1])
    return all(triangle -> root_of(triangle[1]) == shell, triangles)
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
