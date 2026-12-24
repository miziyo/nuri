# 삼각형 표면의 거리와 감김수를 빨리 구하는 상자 트리다.
# 거리: 상자까지의 하한이 지금 최솟값보다 큰 가지를 버린다. 감김수: 먼 가지는 쌍극자 하나로 근사한다.

# 가지 하나. first_child가 0이면 잎이고, 잎은 order[first_item:last_item]의 삼각형을 가진다.
struct TriangleTreeNode
    lo::Point3
    hi::Point3
    first_child::Int
    second_child::Int
    first_item::Int
    last_item::Int
    area_vector::Point3
    center::Point3
    radius_m::Float64
end

"""
    TriangleTree(vertices, triangles)

삼각형을 담는 상자 이진 트리. 가지마다 상자, 넓이 벡터의 합 N = Σ A_t n_t, 넓이 중심 c, 반지름 r을 가진다.
"""
struct TriangleTree
    nodes::Vector{TriangleTreeNode}
    order::Vector{Int}
end

const TREE_LEAF_TRIANGLES = 4
# 쌍극자 근사를 쓰는 거리: |x − c| > 3 r. 부호 판정 (문턱 1/2)에 충분하다.
const DIPOLE_DISTANCE_RATIO = 3.0

function TriangleTree(vertices::Vector{Point3}, triangles::Vector{NTuple{3, Int}})
    centroids = Point3[]
    for triangle in triangles
        corner_sum = add3(add3(vertices[triangle[1]], vertices[triangle[2]]), vertices[triangle[3]])
        push!(centroids, scale3(corner_sum, 1 / 3))
    end
    nodes = TriangleTreeNode[]
    order = collect(eachindex(triangles))
    build_tree_node!(nodes, order, centroids, vertices, triangles, 1, length(triangles))
    return TriangleTree(nodes, order)
end

# order[first_item:last_item]을 담는 가지를 만들고 그 번호를 반환한다.
function build_tree_node!(nodes, order, centroids, vertices, triangles, first_item::Int, last_item::Int)
    lo = (Inf, Inf, Inf)
    hi = (-Inf, -Inf, -Inf)
    centroid_lo = (Inf, Inf, Inf)
    centroid_hi = (-Inf, -Inf, -Inf)
    area_vector = (0.0, 0.0, 0.0)
    weighted_center = (0.0, 0.0, 0.0)
    total_area = 0.0
    for item in first_item:last_item
        triangle = triangles[order[item]]
        a = vertices[triangle[1]]
        b = vertices[triangle[2]]
        c = vertices[triangle[3]]
        lo = min.(lo, a, b, c)
        hi = max.(hi, a, b, c)
        centroid = centroids[order[item]]
        centroid_lo = min.(centroid_lo, centroid)
        centroid_hi = max.(centroid_hi, centroid)
        triangle_vector = scale3(cross3(sub3(b, a), sub3(c, a)), 0.5)
        triangle_area = norm3(triangle_vector)
        area_vector = add3(area_vector, triangle_vector)
        weighted_center = add3(weighted_center, scale3(centroid, triangle_area))
        total_area += triangle_area
    end
    center = total_area > 0 ? scale3(weighted_center, 1 / total_area) : scale3(add3(lo, hi), 0.5)
    # 중심에서 상자의 가장 먼 꼭짓점까지의 거리는 모든 삼각형을 덮는다.
    farthest = max.(abs.(sub3(lo, center)), abs.(sub3(hi, center)))
    radius = norm3(farthest)

    node_index = length(nodes) + 1
    push!(nodes, TriangleTreeNode(lo, hi, 0, 0, first_item, last_item, area_vector, center, radius))
    if last_item - first_item + 1 <= TREE_LEAF_TRIANGLES
        return node_index
    end
    # 중심 좌표가 가장 넓게 퍼진 축에서 가운데 값으로 나눈다.
    spread = sub3(centroid_hi, centroid_lo)
    axis = argmax(spread)
    middle = (first_item + last_item) ÷ 2
    put_smaller_first!(order, item -> centroids[item][axis], first_item, last_item, middle)
    first_child = build_tree_node!(nodes, order, centroids, vertices, triangles, first_item, middle)
    second_child = build_tree_node!(nodes, order, centroids, vertices, triangles, middle + 1, last_item)
    nodes[node_index] = TriangleTreeNode(lo, hi, first_child, second_child, first_item, last_item, area_vector, center, radius)
    return node_index
end

"""
    put_smaller_first!(order, value, first_item, last_item, middle)

`order[first_item:middle]`의 값이 모두 `order[middle+1:last_item]`의 값보다 크지 않게 자리를 바꾼다 (호어의 고르기).
`partialsort!`는 `middle`번째 하나만 제자리에 놓고 나머지는 나누지 않는다 (Julia 1.13에서 확인). 그러면 상자가 줄지 않는다.
"""
function put_smaller_first!(order::Vector{Int}, value, first_item::Int, last_item::Int, middle::Int)
    low, high = first_item, last_item
    while low < high
        pivot = value(order[(low + high) ÷ 2])
        left, right = low, high
        while left <= right
            while value(order[left]) < pivot
                left += 1
            end
            while value(order[right]) > pivot
                right -= 1
            end
            if left <= right
                order[left], order[right] = order[right], order[left]
                left += 1
                right -= 1
            end
        end
        # 이제 order[low:right]의 값은 pivot 이하, order[left:high]의 값은 pivot 이상이다.
        if middle <= right
            high = right
        elseif middle >= left
            low = left
        else
            return nothing
        end
    end
    return nothing
end

function squared_distance_to_node(node::TriangleTreeNode, x::Point3)
    offset = max.(sub3(node.lo, x), sub3(x, node.hi), 0.0)
    return dot3(offset, offset)
end

"""
    closest_triangle(tree, vertices, triangles, x) -> (번호, 점, 거리 제곱)

`x`에 가장 가까운 삼각형의 번호, 그 위의 가장 가까운 점, 거리의 제곱 (m²)을 찾는다.
"""
function closest_triangle(tree::TriangleTree, vertices::Vector{Point3}, triangles::Vector{NTuple{3, Int}}, x::Point3)
    return closest_in_node(tree, vertices, triangles, x, 1, (0, x, Inf))
end

function closest_in_node(tree, vertices, triangles, x::Point3, node_index::Int, best::Tuple{Int, Point3, Float64})
    node = tree.nodes[node_index]
    if node.first_child == 0
        for item in node.first_item:node.last_item
            triangle_index = tree.order[item]
            triangle = triangles[triangle_index]
            point = closest_point_on_triangle(x, vertices[triangle[1]], vertices[triangle[2]], vertices[triangle[3]])
            offset = sub3(x, point)
            squared = dot3(offset, offset)
            if squared < best[3]
                best = (triangle_index, point, squared)
            end
        end
        return best
    end
    # 가까운 자식을 먼저 보면 먼 자식을 버릴 때가 많다.
    near = node.first_child
    far = node.second_child
    near_squared = squared_distance_to_node(tree.nodes[near], x)
    far_squared = squared_distance_to_node(tree.nodes[far], x)
    if far_squared < near_squared
        near, far = far, near
        near_squared, far_squared = far_squared, near_squared
    end
    if near_squared < best[3]
        best = closest_in_node(tree, vertices, triangles, x, near, best)
    end
    if far_squared < best[3]
        best = closest_in_node(tree, vertices, triangles, x, far, best)
    end
    return best
end

"""
    visit_near_triangles(action, tree, vertices, triangles, x, radius_m)

`x`에서 `radius_m` 안에 있는 삼각형마다 `action(번호, 가장 가까운 점, 거리 제곱)`을 부른다.
"""
function visit_near_triangles(action, tree::TriangleTree, vertices, triangles, x::Point3, radius_m::Real)
    limit = Float64(radius_m)^2
    stack = [1]
    while !isempty(stack)
        node = tree.nodes[pop!(stack)]
        if squared_distance_to_node(node, x) > limit
            continue
        end
        if node.first_child != 0
            push!(stack, node.first_child, node.second_child)
            continue
        end
        for item in node.first_item:node.last_item
            triangle_index = tree.order[item]
            triangle = triangles[triangle_index]
            point = closest_point_on_triangle(x, vertices[triangle[1]], vertices[triangle[2]], vertices[triangle[3]])
            offset = sub3(x, point)
            squared = dot3(offset, offset)
            if squared <= limit
                action(triangle_index, point, squared)
            end
        end
    end
    return nothing
end

# 가지 하나가 x에서 이루는 입체각의 합. 먼 가지는 Ω ≈ N·(c − x)/|c − x|³ (쌍극자)이다.
function solid_angle_of_node(tree::TriangleTree, vertices, triangles, x::Point3, node_index::Int)
    node = tree.nodes[node_index]
    offset = sub3(node.center, x)
    distance = norm3(offset)
    if distance > DIPOLE_DISTANCE_RATIO * node.radius_m
        return dot3(node.area_vector, offset) / distance^3
    end
    if node.first_child != 0
        return solid_angle_of_node(tree, vertices, triangles, x, node.first_child) +
               solid_angle_of_node(tree, vertices, triangles, x, node.second_child)
    end
    total = 0.0
    for item in node.first_item:node.last_item
        triangle = triangles[tree.order[item]]
        total += solid_angle(vertices[triangle[1]], vertices[triangle[2]], vertices[triangle[3]], x)
    end
    return total
end

"""
    solid_angle(a, b, c, x) -> Float64

점 x에서 본 삼각형 abc의 부호 있는 입체각 (sr). Van Oosterom–Strackee 식:
tan(Ω/2) = a·(b×c) / (|a||b||c| + (a·b)|c| + (b·c)|a| + (c·a)|b|), 여기서 a, b, c는 x에서 잰 벡터다.
"""
function solid_angle(a_vertex::Point3, b_vertex::Point3, c_vertex::Point3, x::Point3)
    a = sub3(a_vertex, x)
    b = sub3(b_vertex, x)
    c = sub3(c_vertex, x)
    length_a = norm3(a)
    length_b = norm3(b)
    length_c = norm3(c)
    numerator = dot3(a, cross3(b, c))
    denominator = length_a * length_b * length_c + dot3(a, b) * length_c + dot3(b, c) * length_a + dot3(c, a) * length_b
    return 2 * atan(numerator, denominator)
end
