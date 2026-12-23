# 맞닿은 두 부품을 찾아 붙인다. 셸은 가운데 면 위에 있으므로 두 판 두께의 절반만큼 떨어져 있어도 맞닿은 것이다.

# 맞닿은 것으로 보는 여유 거리 / 작은 쪽 요소 크기. 굽은 면의 격자는 서로 이만큼 어긋날 수 있다.
const TIE_SEARCH_RATIO = 0.05

# 처음부터 벽에 닿은 것으로 보는 높이 / 요소 크기
const WALL_TOUCH_RATIO = 0.1

# 부품의 바깥 표면 (사면체는 한 번만 쓰인 면, 셸은 요소 전체)의 삼각형. 절점 번호는 부품 안의 번호다.
function surface_triangles(mesh::CrashMesh)
    triangles = NTuple{3, Int}[]
    for quad in eachcol(mesh.quads)
        push!(triangles, (quad[1], quad[2], quad[3]), (quad[1], quad[3], quad[4]))
    end
    for triangle in eachcol(mesh.triangles)
        push!(triangles, (triangle[1], triangle[2], triangle[3]))
    end
    # 면의 꼭짓점과 변 가운데 절점 (사면체의 절점 순서 12, 23, 31, 14, 24, 34)
    faces = ((1, 3, 2, 7, 6, 5), (1, 2, 4, 5, 9, 8), (2, 3, 4, 6, 10, 9), (3, 1, 4, 7, 8, 10))
    owner = Dict{NTuple{3, Int}, Union{Nothing, NTuple{6, Int}}}()
    for tetrahedron in eachcol(mesh.tetrahedra), face in faces
        nodes = map(position -> tetrahedron[position], face)
        key = Tuple(sort(collect(nodes[1:3])))
        owner[key] = haskey(owner, key) ? nothing : nodes
    end
    for nodes in values(owner)
        if nodes !== nothing
            a, b, c, ab, bc, ca = nodes
            push!(triangles, (a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))
        end
    end
    return triangles
end

# 셸이 가운데 면에서 바깥으로 차지하는 거리 (m). 솔리드는 0이다.
half_thickness(mesh::CrashMesh) = is_shell(mesh) ? maximum(mesh.thicknesses_m) / 2 : 0.0

# 두 부품의 상자가 reach보다 멀면 맞닿을 수 없다.
function boxes_are_apart(first_mesh::CrashMesh, second_mesh::CrashMesh, reach_m::Real)
    for axis in 1:3
        first_low, first_high = extrema(first_mesh.nodes_m[axis, :])
        second_low, second_high = extrema(second_mesh.nodes_m[axis, :])
        if first_low > second_high + reach_m || second_low > first_high + reach_m
            return true
        end
    end
    return false
end

surface_mesh(mesh::CrashMesh) = TriangleMesh([point3(node) for node in eachcol(mesh.nodes_m)], surface_triangles(mesh))

function distance_to_surface(surface::TriangleMesh, position)
    _, _, squared_m2 = closest_triangle(surface.tree, surface.vertices, surface.triangles, point3(position))
    return sqrt(squared_m2)
end

"""
    touching_nodes(from, to, reach_m) -> Vector{Int}

부품 `from`의 표면 절점 가운데 부품 `to`의 표면까지 거리가 d ≤ `reach_m`인 절점의 번호 (부품 안의 번호)다.
"""
function touching_nodes(from::CrashMesh, to::CrashMesh, reach_m::Real)
    if boxes_are_apart(from, to, reach_m)
        return Int[]
    end
    surface = surface_mesh(to)
    candidates = sort!(unique(Iterators.flatten(surface_triangles(from))))
    return filter(node -> distance_to_surface(surface, from.nodes_m[:, node]) <= reach_m, candidates)
end

tie_reach(first_part::CrashPart, second_part::CrashPart) =
    half_thickness(first_part.mesh) + half_thickness(second_part.mesh) +
    TIE_SEARCH_RATIO * min(first_part.element_size_m, second_part.element_size_m)

"""
    find_tie(parts, offsets, a, b, mass_nodes, has_wall) -> PartTie

부품 a와 b가 맞닿은 자리를 찾는다. 요소가 작은 쪽의 절점을 큰 쪽의 면에 붙인다.
찾는 거리는 t_a/2 + t_b/2 + $(TIE_SEARCH_RATIO) h다. 단 질량에 묶인 절점은 이미 강체이므로 뺀다.
처음부터 벽에 닿은 절점 (z ≤ $(WALL_TOUCH_RATIO) h)도 뺀다. 붙인 절점은 벽이 받칠 수 없어서, 앞 끝까지 붙이면 그 판의 끝이 받쳐지지 않는다.
"""
function find_tie(parts::Vector{CrashPart}, offsets, a::Integer, b::Integer, mass_nodes=Int[], has_wall::Bool=false)
    main, secondary = parts[a].element_size_m >= parts[b].element_size_m ? (a, b) : (b, a)
    reach_m = tie_reach(parts[a], parts[b])
    nodes = offsets[secondary] .+ touching_nodes(parts[secondary].mesh, parts[main].mesh, reach_m)
    nodes = setdiff(nodes, mass_nodes)
    if has_wall
        heights_m = parts[secondary].mesh.nodes_m[3, :]
        above_wall = filter(node -> heights_m[node - offsets[secondary]] > WALL_TOUCH_RATIO * parts[secondary].element_size_m, nodes)
        # 판 전체가 벽에 누워 있으면 뺄 수 없다. 이때는 상대 부품이 벽과 이 판 사이의 힘을 받는다.
        nodes = length(above_wall) >= 3 ? above_wall : nodes
    end
    if length(nodes) < 3
        throw(ArgumentError("parts $(repr(parts[a].name)) and $(repr(parts[b].name)) do not touch: only $(length(nodes)) nodes are within $(reach_m) m"))
    end
    main_nodes = offsets[main] .+ touching_nodes(parts[main].mesh, parts[secondary].mesh, reach_m)
    return PartTie(main, secondary, nodes, main_nodes, reach_m)
end
