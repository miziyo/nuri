# 매개변수 평면의 제약 Delaunay 삼각분할이다.
# 점을 하나씩 넣고 (Lawson 뒤집기), 경계 선분을 강제하고 (Sloan 1993), 안쪽 삼각형을 표시한다.

"""
    FaceMeshError(message)

면 하나를 삼각형으로 나누지 못함. 경계 꺾은선이 서로 만날 때 등이다. 더 작은 허용 오차로 다시 시도한다.
"""
struct FaceMeshError <: Exception
    message::String
end

Base.showerror(io::IO, error::FaceMeshError) = print(io, "FaceMeshError: ", error.message)

const Point2 = NTuple{2, Float64}

"""
    orientation(a, b, c) -> Int

삼각형 abc의 방향: 반시계 1, 시계 −1, 한 직선 0. 부호는 (b − a) × (c − a)와 같다.
반올림 오차 한계 안이면 512비트로 다시 계산한다 (배정도 입력에서 이 크기의 식은 정확하다).
"""
function orientation(a::Point2, b::Point2, c::Point2)
    left = (b[1] - a[1]) * (c[2] - a[2])
    right = (b[2] - a[2]) * (c[1] - a[1])
    determinant = left - right
    if abs(determinant) > 4e-16 * (abs(left) + abs(right))
        return determinant > 0 ? 1 : -1
    end
    return setprecision(BigFloat, 512) do
        ax, ay, bx, by, cx, cy = big.((a[1], a[2], b[1], b[2], c[1], c[2]))
        Int(sign((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)))
    end
end

"""
    in_circumcircle(a, b, c, d) -> Bool

반시계 삼각형 abc의 외접원 안에 d가 있으면 참. 외접원 위 (반올림 한계 안)는 거짓으로 보아 뒤집기가 끝나게 한다.
"""
function in_circumcircle(a::Point2, b::Point2, c::Point2, d::Point2)
    adx = a[1] - d[1]
    ady = a[2] - d[2]
    bdx = b[1] - d[1]
    bdy = b[2] - d[2]
    cdx = c[1] - d[1]
    cdy = c[2] - d[2]
    a_square = adx^2 + ady^2
    b_square = bdx^2 + bdy^2
    c_square = cdx^2 + cdy^2
    determinant = a_square * (bdx * cdy - bdy * cdx) + b_square * (cdx * ady - cdy * adx) + c_square * (adx * bdy - ady * bdx)
    permanent = a_square * (abs(bdx * cdy) + abs(bdy * cdx)) + b_square * (abs(cdx * ady) + abs(cdy * adx)) +
                c_square * (abs(adx * bdy) + abs(ady * bdx))
    return determinant > 1e-14 * permanent
end

# 경계 표시: 0 = 경계 아님, 1 = 홀수 번 지나는 경계 (안·밖이 바뀜), 2 = 짝수 번 지나는 경계
const NOT_CONSTRAINED = 0x00

"""
    PlanarTriangulation

삼각형 t의 꼭짓점은 `corners[t]` (반시계), `neighbors[t][i]`는 꼭짓점 i의 맞은편 변을 나눠 가진 삼각형 (0 = 없음),
`marks[t][i]`는 그 변의 경계 표시다. 처음 점 세 개는 모든 점을 담는 큰 삼각형이다.
"""
mutable struct PlanarTriangulation
    points::Vector{Point2}
    corners::Vector{NTuple{3, Int}}
    neighbors::Vector{NTuple{3, Int}}
    marks::Vector{NTuple{3, UInt8}}
    inside::Vector{Bool}
    triangle_of_point::Vector{Int}
    last_triangle::Int
end

const HELPER_POINTS = 3

function PlanarTriangulation(lo::Point2, hi::Point2)
    center = ((lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2)
    size = max(hi[1] - lo[1], hi[2] - lo[2])
    if size <= 0
        throw(FaceMeshError("face boundary has zero size in parameter space"))
    end
    far = 50 * size
    points = Point2[(center[1] - far, center[2] - far), (center[1] + far, center[2] - far), (center[1], center[2] + far)]
    return PlanarTriangulation(points, [(1, 2, 3)], [(0, 0, 0)], [(NOT_CONSTRAINED, NOT_CONSTRAINED, NOT_CONSTRAINED)],
                               [false], [1, 1, 1], 1)
end

next_corner(index::Int) = index == 3 ? 1 : index + 1
previous_corner(index::Int) = index == 1 ? 3 : index - 1
corner_index(corners::NTuple{3, Int}, point::Int) = corners[1] == point ? 1 : (corners[2] == point ? 2 : 3)

function set_triangle!(mesh::PlanarTriangulation, triangle::Int, corners, neighbors, marks, inside::Bool)
    mesh.corners[triangle] = corners
    mesh.neighbors[triangle] = neighbors
    mesh.marks[triangle] = marks
    mesh.inside[triangle] = inside
    for corner in corners
        mesh.triangle_of_point[corner] = triangle
    end
    return nothing
end

function add_triangle!(mesh::PlanarTriangulation)
    push!(mesh.corners, (0, 0, 0))
    push!(mesh.neighbors, (0, 0, 0))
    push!(mesh.marks, (NOT_CONSTRAINED, NOT_CONSTRAINED, NOT_CONSTRAINED))
    push!(mesh.inside, false)
    return length(mesh.corners)
end

# 이웃 `triangle`이 old를 가리키던 것을 new로 바꾼다.
function replace_neighbor!(mesh::PlanarTriangulation, triangle::Int, old::Int, new::Int)
    if triangle == 0
        return nothing
    end
    mesh.neighbors[triangle] = map(neighbor -> neighbor == old ? new : neighbor, mesh.neighbors[triangle])
    return nothing
end

"""
    locate_point(mesh, p) -> (삼각형, 변)

p를 담는 삼각형을 걸어서 찾는다. p가 변 위에 있으면 그 변의 번호 (맞은편 꼭짓점 번호), 아니면 0이다.
"""
function locate_point(mesh::PlanarTriangulation, p::Point2)
    triangle = mesh.last_triangle
    for step in 1:(4 * length(mesh.corners) + 100)
        corners = mesh.corners[triangle]
        moved = false
        on_edge = 0
        # 시작하는 변을 바꿔 가며 보면 제자리를 도는 일이 없다.
        for offset in 0:2
            index = mod1(step + offset, 3)
            a = mesh.points[corners[next_corner(index)]]
            b = mesh.points[corners[previous_corner(index)]]
            side = orientation(a, b, p)
            if side < 0
                triangle = mesh.neighbors[triangle][index]
                if triangle == 0
                    throw(FaceMeshError("point is outside the helper triangle"))
                end
                moved = true
                break
            elseif side == 0
                on_edge = index
            end
        end
        if !moved
            mesh.last_triangle = triangle
            return triangle, on_edge
        end
    end
    throw(FaceMeshError("point location did not finish"))
end

"""
    insert_point!(mesh, p; allow_boundary=true) -> Int

점을 넣고 번호를 반환한다. 이미 있는 점이면 그 번호를 준다. `allow_boundary`가 거짓이면
경계 선분 위의 점과 바깥 삼각형의 점은 넣지 않고 0을 반환한다 (안쪽 점 추가용).
"""
function insert_point!(mesh::PlanarTriangulation, p::Point2; allow_boundary::Bool=true)
    triangle, edge = locate_point(mesh, p)
    for corner in mesh.corners[triangle]
        if mesh.points[corner] == p
            return allow_boundary ? corner : 0
        end
    end
    if !allow_boundary && (!mesh.inside[triangle] || (edge != 0 && mesh.marks[triangle][edge] != NOT_CONSTRAINED))
        return 0
    end
    push!(mesh.points, p)
    push!(mesh.triangle_of_point, 0)
    point = length(mesh.points)
    if edge == 0
        split_triangle!(mesh, triangle, point)
    else
        split_edge!(mesh, triangle, edge, point)
    end
    return point
end

function split_triangle!(mesh::PlanarTriangulation, triangle::Int, point::Int)
    a, b, c = mesh.corners[triangle]
    na, nb, nc = mesh.neighbors[triangle]
    ma, mb, mc = mesh.marks[triangle]
    inside = mesh.inside[triangle]
    second = add_triangle!(mesh)
    third = add_triangle!(mesh)
    free = NOT_CONSTRAINED
    # 새 삼각형 (점, b, c), (점, c, a), (점, a, b). 첫 꼭짓점의 맞은편 변이 원래 변이다.
    set_triangle!(mesh, triangle, (point, b, c), (na, second, third), (ma, free, free), inside)
    set_triangle!(mesh, second, (point, c, a), (nb, third, triangle), (mb, free, free), inside)
    set_triangle!(mesh, third, (point, a, b), (nc, triangle, second), (mc, free, free), inside)
    replace_neighbor!(mesh, nb, triangle, second)
    replace_neighbor!(mesh, nc, triangle, third)
    legalize!(mesh, [triangle, second, third], point)
    return nothing
end

function split_edge!(mesh::PlanarTriangulation, triangle::Int, edge::Int, point::Int)
    other = mesh.neighbors[triangle][edge]
    if other == 0
        throw(FaceMeshError("point lies on the helper triangle"))
    end
    # triangle = (c, a, b)에서 변 ab 위의 점, other = (d, b, a)
    c = mesh.corners[triangle][edge]
    a = mesh.corners[triangle][next_corner(edge)]
    b = mesh.corners[triangle][previous_corner(edge)]
    neighbor_bc = mesh.neighbors[triangle][next_corner(edge)]
    neighbor_ca = mesh.neighbors[triangle][previous_corner(edge)]
    mark_ab = mesh.marks[triangle][edge]
    mark_bc = mesh.marks[triangle][next_corner(edge)]
    mark_ca = mesh.marks[triangle][previous_corner(edge)]
    other_edge = findfirst(==(triangle), mesh.neighbors[other])
    d = mesh.corners[other][other_edge]
    neighbor_ad = mesh.neighbors[other][next_corner(other_edge)]
    neighbor_db = mesh.neighbors[other][previous_corner(other_edge)]
    mark_ad = mesh.marks[other][next_corner(other_edge)]
    mark_db = mesh.marks[other][previous_corner(other_edge)]
    first_inside = mesh.inside[triangle]
    second_inside = mesh.inside[other]
    third = add_triangle!(mesh)
    fourth = add_triangle!(mesh)
    free = NOT_CONSTRAINED
    # 네 삼각형: (점, b, c), (점, c, a), (점, a, d), (점, d, b)
    set_triangle!(mesh, triangle, (point, b, c), (neighbor_bc, third, fourth), (mark_bc, free, mark_ab), first_inside)
    set_triangle!(mesh, third, (point, c, a), (neighbor_ca, other, triangle), (mark_ca, mark_ab, free), first_inside)
    set_triangle!(mesh, other, (point, a, d), (neighbor_ad, fourth, third), (mark_ad, free, mark_ab), second_inside)
    set_triangle!(mesh, fourth, (point, d, b), (neighbor_db, triangle, other), (mark_db, mark_ab, free), second_inside)
    replace_neighbor!(mesh, neighbor_ca, triangle, third)
    replace_neighbor!(mesh, neighbor_db, other, fourth)
    legalize!(mesh, [triangle, third, other, fourth], point)
    return nothing
end

# 새 점의 맞은편 변이 Delaunay 조건을 어기면 뒤집는다. 경계 변은 뒤집지 않는다.
function legalize!(mesh::PlanarTriangulation, stack::Vector{Int}, point::Int)
    while !isempty(stack)
        triangle = pop!(stack)
        edge = corner_index(mesh.corners[triangle], point)
        other = mesh.neighbors[triangle][edge]
        if other == 0 || mesh.marks[triangle][edge] != NOT_CONSTRAINED
            continue
        end
        opposite = mesh.corners[other][findfirst(==(triangle), mesh.neighbors[other])]
        a, b, c = mesh.corners[triangle]
        if in_circumcircle(mesh.points[a], mesh.points[b], mesh.points[c], mesh.points[opposite])
            flip_edge!(mesh, triangle, edge)
            push!(stack, triangle, other)
        end
    end
    return nothing
end

"""
    flip_edge!(mesh, triangle, edge)

사각형 p–a–q–b의 대각선 ab를 pq로 바꾼다. p는 `triangle`의 `edge` 꼭짓점, q는 맞은편 삼각형의 꼭짓점이다.
"""
function flip_edge!(mesh::PlanarTriangulation, triangle::Int, edge::Int)
    other = mesh.neighbors[triangle][edge]
    p = mesh.corners[triangle][edge]
    a = mesh.corners[triangle][next_corner(edge)]
    b = mesh.corners[triangle][previous_corner(edge)]
    neighbor_bp = mesh.neighbors[triangle][next_corner(edge)]
    neighbor_pa = mesh.neighbors[triangle][previous_corner(edge)]
    mark_bp = mesh.marks[triangle][next_corner(edge)]
    mark_pa = mesh.marks[triangle][previous_corner(edge)]
    other_edge = findfirst(==(triangle), mesh.neighbors[other])
    q = mesh.corners[other][other_edge]
    # other = (q, b, a)
    neighbor_aq = mesh.neighbors[other][next_corner(other_edge)]
    neighbor_qb = mesh.neighbors[other][previous_corner(other_edge)]
    mark_aq = mesh.marks[other][next_corner(other_edge)]
    mark_qb = mesh.marks[other][previous_corner(other_edge)]
    inside = mesh.inside[triangle]
    free = NOT_CONSTRAINED
    set_triangle!(mesh, triangle, (p, a, q), (neighbor_aq, other, neighbor_pa), (mark_aq, free, mark_pa), inside)
    set_triangle!(mesh, other, (p, q, b), (neighbor_qb, neighbor_bp, triangle), (mark_qb, mark_bp, free), inside)
    replace_neighbor!(mesh, neighbor_aq, other, triangle)
    replace_neighbor!(mesh, neighbor_bp, triangle, other)
    return nothing
end

# 변 ab를 가진 삼각형과 변 번호. a 둘레를 돌며 찾고, 없으면 (0, 0)이다.
function find_edge(mesh::PlanarTriangulation, a::Int, b::Int)
    start = mesh.triangle_of_point[a]
    triangle = start
    while true
        index = corner_index(mesh.corners[triangle], a)
        if mesh.corners[triangle][next_corner(index)] == b
            return triangle, previous_corner(index)
        end
        # a를 지나는 다음 변 (a, 이전 꼭짓점)을 건넌다.
        triangle = mesh.neighbors[triangle][next_corner(index)]
        if triangle == 0
            throw(FaceMeshError("vertex reaches the helper triangle"))
        end
        if triangle == start
            return 0, 0
        end
    end
end

# 선분 ab가 건너는 변의 목록. 선분 위에 다른 점이 있으면 그 점의 번호도 준다 (없으면 0).
function crossed_edges(mesh::PlanarTriangulation, a::Int, b::Int)
    pa = mesh.points[a]
    pb = mesh.points[b]
    edges = NTuple{2, Int}[]
    start = mesh.triangle_of_point[a]
    triangle = start
    right = 0
    left = 0
    entry = 0
    while true
        index = corner_index(mesh.corners[triangle], a)
        c = mesh.corners[triangle][next_corner(index)]
        d = mesh.corners[triangle][previous_corner(index)]
        side_c = orientation(pa, pb, mesh.points[c])
        side_d = orientation(pa, pb, mesh.points[d])
        ahead = (mesh.points[c][1] - pa[1]) * (pb[1] - pa[1]) + (mesh.points[c][2] - pa[2]) * (pb[2] - pa[2]) > 0
        if side_c == 0 && ahead
            return edges, c
        end
        if side_c < 0 && side_d > 0
            right = c
            left = d
            entry = index
            break
        end
        triangle = mesh.neighbors[triangle][next_corner(index)]
        if triangle == start || triangle == 0
            throw(FaceMeshError("boundary segment direction was not found"))
        end
    end
    while true
        if mesh.marks[triangle][entry] != NOT_CONSTRAINED
            throw(FaceMeshError("boundary segments cross in parameter space"))
        end
        push!(edges, (right, left))
        other = mesh.neighbors[triangle][entry]
        q_index = findfirst(==(triangle), mesh.neighbors[other])
        q = mesh.corners[other][q_index]
        if q == b
            return edges, 0
        end
        side = orientation(pa, pb, mesh.points[q])
        if side == 0
            return edges, q
        elseif side > 0
            left = q
        else
            right = q
        end
        triangle = other
        # 다음에 건널 변 (right, left)의 맞은편 꼭짓점
        entry = findfirst(corner -> corner != right && corner != left, mesh.corners[triangle])
    end
end

function mark_edge!(mesh::PlanarTriangulation, triangle::Int, edge::Int)
    old = mesh.marks[triangle][edge]
    new = old == 0x01 ? 0x02 : 0x01
    other = mesh.neighbors[triangle][edge]
    other_edge = findfirst(==(triangle), mesh.neighbors[other])
    mesh.marks[triangle] = Base.setindex(mesh.marks[triangle], new, edge)
    mesh.marks[other] = Base.setindex(mesh.marks[other], new, other_edge)
    return nothing
end

"""
    insert_segment!(mesh, a, b)

점 번호 a, b를 잇는 경계 선분을 삼각분할의 변으로 만든다. 건너는 변을 뒤집어 없앤다.
선분 위에 다른 점이 있으면 거기서 나눈다. 다른 경계 선분과 만나면 `FaceMeshError`를 던진다.
"""
function insert_segment!(mesh::PlanarTriangulation, a::Int, b::Int)
    if a == b
        return nothing
    end
    triangle, edge = find_edge(mesh, a, b)
    if triangle != 0
        mark_edge!(mesh, triangle, edge)
        return nothing
    end
    crossing, blocking_point = crossed_edges(mesh, a, b)
    if blocking_point != 0
        insert_segment!(mesh, a, blocking_point)
        insert_segment!(mesh, blocking_point, b)
        return nothing
    end
    pa = mesh.points[a]
    pb = mesh.points[b]
    new_edges = NTuple{2, Int}[]
    attempts = 0
    limit = 50 * length(crossing)^2 + 1000
    while !isempty(crossing)
        attempts += 1
        if attempts > limit
            throw(FaceMeshError("boundary segment could not be recovered"))
        end
        c, d = popfirst!(crossing)
        triangle, edge = find_edge(mesh, c, d)
        other = mesh.neighbors[triangle][edge]
        p = mesh.corners[triangle][edge]
        q = mesh.corners[other][findfirst(==(triangle), mesh.neighbors[other])]
        # 사각형이 볼록할 때만 뒤집을 수 있다.
        convex = orientation(mesh.points[p], mesh.points[c], mesh.points[q]) * orientation(mesh.points[p], mesh.points[d], mesh.points[q]) < 0
        if !convex
            push!(crossing, (c, d))
            continue
        end
        flip_edge!(mesh, triangle, edge)
        still_crosses = p != a && p != b && q != a && q != b &&
                        orientation(pa, pb, mesh.points[p]) * orientation(pa, pb, mesh.points[q]) < 0
        if still_crosses
            push!(crossing, (p, q))
        else
            push!(new_edges, (p, q))
        end
    end
    triangle, edge = find_edge(mesh, a, b)
    if triangle == 0
        throw(FaceMeshError("boundary segment is missing after edge flips"))
    end
    mark_edge!(mesh, triangle, edge)
    restore_delaunay!(mesh, new_edges)
    return nothing
end

# 경계 선분을 넣으며 생긴 변을 다시 Delaunay로 만든다.
function restore_delaunay!(mesh::PlanarTriangulation, edges::Vector{NTuple{2, Int}})
    for _ in 1:20
        changed = false
        for position in eachindex(edges)
            a, b = edges[position]
            triangle, edge = find_edge(mesh, a, b)
            if triangle == 0 || mesh.marks[triangle][edge] != NOT_CONSTRAINED
                continue
            end
            other = mesh.neighbors[triangle][edge]
            p = mesh.corners[triangle][edge]
            q = mesh.corners[other][findfirst(==(triangle), mesh.neighbors[other])]
            corners = mesh.corners[triangle]
            if in_circumcircle(mesh.points[corners[1]], mesh.points[corners[2]], mesh.points[corners[3]], mesh.points[q])
                flip_edge!(mesh, triangle, edge)
                edges[position] = (p, q)
                changed = true
            end
        end
        if !changed
            break
        end
    end
    return nothing
end

"""
    mark_inside!(mesh)

바깥 (큰 삼각형의 꼭짓점을 가진 삼각형)에서 시작해 경계를 건널 때마다 안·밖을 바꾼다 (짝홀 규칙).
"""
function mark_inside!(mesh::PlanarTriangulation)
    visited = falses(length(mesh.corners))
    start = mesh.triangle_of_point[1]
    mesh.inside[start] = false
    visited[start] = true
    stack = [start]
    while !isempty(stack)
        triangle = pop!(stack)
        for edge in 1:3
            other = mesh.neighbors[triangle][edge]
            if other == 0
                continue
            end
            crosses = mesh.marks[triangle][edge] == 0x01
            inside = crosses ? !mesh.inside[triangle] : mesh.inside[triangle]
            if visited[other]
                if mesh.inside[other] != inside
                    throw(FaceMeshError("face boundary is not closed in parameter space"))
                end
                continue
            end
            mesh.inside[other] = inside
            visited[other] = true
            push!(stack, other)
        end
    end
    return nothing
end
