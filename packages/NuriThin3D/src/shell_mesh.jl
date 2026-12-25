# 껍질의 면을 절점 9개의 사각형 요소로 나눈다. 맞닿은 면은 변의 절점을 함께 쓴다.

# 이웃한 요소의 법선이 이보다 적게 꺾이면 매끄러운 면으로 보고 절점의 법선을 평균한다.
const SMOOTH_ANGLE_COSINE = cosd(20)
# 관의 둘레를 나누는 가장 작은 수
const LEAST_RING_DIVISIONS = 8

quad_edges(face::NTuple{4, Int}) = [minmax(face[k], face[mod1(k + 1, 4)]) for k in 1:4]
cylinder_length(tube::CylinderFace) = norm3(sub3(tube.stop_m, tube.start_m))

function default_shell_size(model::ThinModel)
    area_m2 = 0.0
    for shell in model.shells
        if shell.shape isa CylinderFace
            area_m2 += 2 * pi * shell.shape.radius_m * cylinder_length(shell.shape)
            continue
        end
        for face in shell.shape
            a, b, c, d = (model.points[number] for number in face)
            area_m2 += norm3(cross3(sub3(c, a), sub3(d, b))) / 2
        end
    end
    return sqrt(area_m2 / DEFAULT_SHELL_ELEMENTS)
end

function add_shells!(mesh::ThinMesh, model::ThinModel, element_size_m::Real)
    faces = [(part, face) for (part, shell) in enumerate(model.shells) if shell.shape isa Vector for face in shell.shape]
    check_shared_edges(model, last.(faces))
    counts = edge_divisions(model, last.(faces), element_size_m)
    for (edge, count) in sort(collect(counts))
        start, stop = model.points[edge[1]], model.points[edge[2]]
        inner = length(mesh.coordinates_m) .+ (1:(2 * count - 1))
        append!(mesh.coordinates_m, [add3(start, scale3(sub3(stop, start), step / (2 * count))) for step in 1:(2 * count - 1)])
        mesh.edge_nodes[edge] = [edge[1]; inner; edge[2]]
    end
    flat = Tuple{NTuple{9, Int}, Int}[]
    foreach(((part, face),) -> append!(flat, face_elements!(mesh, face, part)), faces)
    for (part, shell) in enumerate(model.shells)
        if shell.shape isa CylinderFace
            append!(flat, tube_elements!(mesh, model, part, element_size_m))
        end
    end
    append!(mesh.shells, with_normals(mesh.coordinates_m, flat))
    return mesh
end

# 마주 보는 변은 같은 수로 나눈다. 변을 함께 쓰는 면을 따라 이 규칙이 퍼지므로, 이어진 변을 한 묶음으로 모아 가장 큰 수를 쓴다.
function edge_divisions(model::ThinModel, faces, element_size_m::Real)
    parent = Dict(edge => edge for face in faces for edge in quad_edges(face))
    root(edge) = parent[edge] == edge ? edge : (parent[edge] = root(parent[edge]))
    for face in faces
        edges = quad_edges(face)
        parent[root(edges[1])] = root(edges[3])
        parent[root(edges[2])] = root(edges[4])
    end
    counts = Dict{NTuple{2, Int}, Int}()
    for edge in keys(parent)
        length_m = norm3(sub3(model.points[edge[2]], model.points[edge[1]]))
        counts[root(edge)] = max(get(counts, root(edge), 1), division_count(length_m, element_size_m))
    end
    return Dict(edge => counts[root(edge)] for edge in keys(parent))
end

# 다른 면의 꼭짓점이 변의 중간에 놓이면 그 자리의 절점이 이어지지 않는다.
function check_shared_edges(model::ThinModel, faces)
    corners = Set(number for face in faces for number in face)
    for face in faces, edge in quad_edges(face)
        between = [number for number in points_along(model.points, edge)[2:(end - 1)] if number in corners]
        if !isempty(between)
            throw(ArgumentError("point $(first(between)) lies inside the edge $(edge) of a shell; split the face there so that both faces share whole edges"))
        end
    end
    return nothing
end

# 격자 절점의 번호 (홀수 × 홀수)를 아홉 절점 요소로 묶는다.
function grid_elements(grid::Matrix{Int}, part::Integer)
    return [((grid[i, j], grid[i + 2, j], grid[i + 2, j + 2], grid[i, j + 2], grid[i + 1, j], grid[i + 2, j + 1], grid[i + 1, j + 2], grid[i, j + 1], grid[i + 1, j + 1]), part)
            for i in 1:2:(size(grid, 1) - 2) for j in 1:2:(size(grid, 2) - 2)]
end

function face_elements!(mesh::ThinMesh, face::NTuple{4, Int}, part::Integer)
    along(first_point, last_point) = (nodes = mesh.edge_nodes[minmax(first_point, last_point)]; first(nodes) == first_point ? nodes : reverse(nodes))
    bottom, top = along(face[1], face[2]), along(face[4], face[3])
    left, right = along(face[1], face[4]), along(face[2], face[3])
    grid = zeros(Int, length(bottom), length(left))
    grid[:, 1], grid[:, end], grid[1, :], grid[end, :] = bottom, top, left, right
    corners = [mesh.coordinates_m[number] for number in face]
    for j in 2:(length(left) - 1), i in 2:(length(bottom) - 1)
        x, y = (i - 1) / (length(bottom) - 1), (j - 1) / (length(left) - 1)
        weights = ((1 - x) * (1 - y), x * (1 - y), x * y, (1 - x) * y)
        push!(mesh.coordinates_m, reduce(add3, scale3.(corners, weights)))
        grid[i, j] = length(mesh.coordinates_m)
    end
    return grid_elements(grid, part)
end

# 관에 놓인 모델의 점마다 (번호, 축을 따라 잰 거리, 각)
function points_on_tube(points::Vector{Point3}, tube::CylinderFace, frame)
    found = Tuple{Int, Float64, Float64}[]
    axis, first_side, second_side = frame
    for (number, point) in enumerate(points)
        offset = sub3(point, tube.start_m)
        height_m = dot3(offset, axis)
        x, y = dot3(offset, first_side), dot3(offset, second_side)
        tolerance_m = 1e-6 * tube.radius_m
        if abs(hypot(x, y) - tube.radius_m) <= tolerance_m && -tolerance_m <= height_m <= cylinder_length(tube) + tolerance_m
            push!(found, (number, clamp(height_m, 0.0, cylinder_length(tube)), mod(atan(y, x), 2 * pi)))
        end
    end
    return found
end

# 꼭 지나야 할 값 `stops` (커지는 차례) 사이를 `size`보다 길지 않게 나누고 가운데 절점을 넣는다.
function stations(stops, size::Real)
    values = [first(stops)]
    for (start, stop) in zip(stops[1:(end - 1)], stops[2:end])
        count = 2 * division_count(stop - start, size)
        append!(values, [start + (stop - start) * step / count for step in 1:count])
    end
    return values
end

distinct(values, tolerance) = [value for (index, value) in enumerate(values) if index == 1 || value - values[index - 1] > tolerance]

function tube_elements!(mesh::ThinMesh, model::ThinModel, part::Integer, element_size_m::Real)
    tube = model.shells[part].shape
    length_m = cylinder_length(tube)
    frame = Tuple(Tuple(row) for row in eachrow(beam_axes(tube.start_m, tube.stop_m, nothing)))
    axis, side_y, side_z = frame
    placed = points_on_tube(model.points, tube, frame)
    heights = stations(distinct(sort([0.0; length_m; [height_m for (_, height_m, _) in placed]]), 1e-6 * length_m), element_size_m)
    angles = distinct(sort([angle for (_, _, angle) in placed]), 1e-6)
    first_angle = isempty(angles) ? 0.0 : first(angles)
    step = min(element_size_m / tube.radius_m, 2 * pi / LEAST_RING_DIVISIONS)
    ring = stations([isempty(angles) ? [0.0] : angles; first_angle + 2 * pi], step)
    grid = zeros(Int, length(ring), length(heights))
    for (number, height_m, angle) in placed
        difference(value) = abs(rem(value - angle, 2 * pi, RoundNearest))
        grid[argmin(difference.(ring[1:(end - 1)])), argmin(abs.(heights .- height_m))] = number
    end
    for j in eachindex(heights), i in 1:(length(ring) - 1)
        if grid[i, j] == 0
            outward = add3(scale3(side_y, cos(ring[i])), scale3(side_z, sin(ring[i])))
            push!(mesh.coordinates_m, add3(tube.start_m, add3(scale3(axis, heights[j]), scale3(outward, tube.radius_m))))
            grid[i, j] = length(mesh.coordinates_m)
        end
    end
    grid[end, :] .= grid[1, :]
    name = model.shells[part].name
    mesh.end_nodes[(name, :start)], mesh.end_nodes[(name, :stop)] = grid[:, 1], grid[:, end]
    return grid_elements(grid, part)
end

# 절점의 법선: 요소의 법선을 재고, 같은 껍질에서 매끄럽게 이어진 이웃과 평균한다. 접힌 자리에서는 요소마다 자기 법선을 쓴다.
function with_normals(coordinates::Vector{Point3}, flat)
    shapes = [shell_shape(r, s) for (r, s) in SHELL_NODE_PLACES]
    own = map(flat) do (nodes, _)
        places = [coordinates[node] for node in nodes]
        return ntuple(SHELL_NODES) do k
            g_r = reduce(add3, scale3.(places, shapes[k].slopes_r))
            g_s = reduce(add3, scale3.(places, shapes[k].slopes_s))
            normal = cross3(g_r, g_s)
            if norm3(normal) <= 1e-9 * norm3(g_r) * norm3(g_s)
                throw(ArgumentError("a shell element at $(places[k]) has no area; list the four points of the face in order around it"))
            end
            return scale3(normal, 1 / norm3(normal))
        end
    end
    users = Dict{Tuple{Int, Int}, Vector{Point3}}()
    for ((nodes, part), normals) in zip(flat, own), k in 1:SHELL_NODES
        push!(get!(users, (part, nodes[k]), Point3[]), normals[k])
    end
    return map(zip(flat, own)) do ((nodes, part), normals)
        smooth = ntuple(SHELL_NODES) do k
            total = reduce(add3, [other for other in users[(part, nodes[k])] if dot3(other, normals[k]) >= SMOOTH_ANGLE_COSINE])
            return scale3(total, 1 / norm3(total))
        end
        return ShellElement(nodes, part, smooth)
    end
end
