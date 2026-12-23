# 얇은 판 구조의 셸 격자를 만든다. 절점은 판 두께의 가운데 면 위에 있다.

"""
    ShellMesh(nodes_m, quads)

사각형 셸 격자다. 요소 e의 네 꼭짓점은 `quads[:, e]`이고, 순서의 오른손 방향이 바깥 법선이다.

# 인자
- `nodes_m`: 절점 좌표 (m), 크기 3 × 절점 수.
- `quads`: 절점 번호 (1부터), 크기 4 × 요소 수.
"""
struct ShellMesh
    nodes_m::Matrix{Float64}
    quads::Matrix{Int}
end

"""
    node_count(mesh) -> Int

격자의 절점 수 N이다.
"""
node_count(mesh::ShellMesh) = size(mesh.nodes_m, 2)

"""
    element_count(mesh) -> Int

격자의 셸 요소 수다.
"""
element_count(mesh::ShellMesh) = size(mesh.quads, 2)

# 셸 전체의 넓이 (m²). 사각형마다 대각선 두 개의 외적을 쓴다: A = |d₁ × d₂| / 2.
function mesh_area(mesh::ShellMesh)
    area_m2 = 0.0
    for element in axes(mesh.quads, 2)
        corners = mesh.nodes_m[:, mesh.quads[:, element]]
        first_diagonal = corners[:, 3] - corners[:, 1]
        second_diagonal = corners[:, 4] - corners[:, 2]
        normal_x = first_diagonal[2] * second_diagonal[3] - first_diagonal[3] * second_diagonal[2]
        normal_y = first_diagonal[3] * second_diagonal[1] - first_diagonal[1] * second_diagonal[3]
        normal_z = first_diagonal[1] * second_diagonal[2] - first_diagonal[2] * second_diagonal[1]
        area_m2 += sqrt(normal_x^2 + normal_y^2 + normal_z^2) / 2
    end
    return area_m2
end

"""
    box_tube_mesh(width_m, height_m, length_m, element_size_m; imperfection_m=0, fold_length_m=0) -> ShellMesh

z축 방향으로 놓인 각관이다. 앞 끝은 z = 0, 뒤 끝은 z = `length_m`이고 단면 중심은 z축 위에 있다.
절점은 z가 작은 고리부터 차례로 번호를 매긴다. 요소 크기는 변마다 정수 개로 나뉘게 맞춘다.

`imperfection_m`이 0보다 크면 앞 끝에서 `fold_length_m` 안의 벽을 a sin(π z / fold_length) cos(π s / 변)만큼 휜다.
x 방향 벽은 밖으로, y 방향 벽은 안으로 휘어서 첫 접힘이 앞 끝에서 시작한다. 모서리는 움직이지 않는다.
"""
function box_tube_mesh(width_m::Real, height_m::Real, length_m::Real, element_size_m::Real;
                       imperfection_m::Real=0.0, fold_length_m::Real=0.0)
    if min(width_m, height_m, length_m, element_size_m) <= 0
        throw(ArgumentError("box tube width, height, length and element size must be positive"))
    end
    if imperfection_m > 0 && fold_length_m <= 0
        throw(ArgumentError("fold_length_m must be positive when imperfection_m is used"))
    end
    width_count = max(round(Int, width_m / element_size_m), 1)
    height_count = max(round(Int, height_m / element_size_m), 1)
    length_count = max(round(Int, length_m / element_size_m), 1)
    half_width = width_m / 2
    half_height = height_m / 2

    # 단면 둘레를 반시계 방향으로 돈다. 벽마다 바깥 방향과, 휨의 부호 (x 벽 +1, y 벽 −1)를 적는다.
    ring = NamedTuple{(:x, :y, :shift_x, :shift_y), NTuple{4, Float64}}[]
    for i in 0:width_count-1
        x = -half_width + width_m * i / width_count
        push!(ring, (x=x, y=-half_height, shift_x=0.0, shift_y=cospi(x / width_m)))
    end
    for i in 0:height_count-1
        y = -half_height + height_m * i / height_count
        push!(ring, (x=half_width, y=y, shift_x=cospi(y / height_m), shift_y=0.0))
    end
    for i in 0:width_count-1
        x = half_width - width_m * i / width_count
        push!(ring, (x=x, y=half_height, shift_x=0.0, shift_y=-cospi(x / width_m)))
    end
    for i in 0:height_count-1
        y = half_height - height_m * i / height_count
        push!(ring, (x=-half_width, y=y, shift_x=-cospi(y / height_m), shift_y=0.0))
    end

    ring_size = length(ring)
    nodes_m = zeros(3, ring_size * (length_count + 1))
    for layer in 0:length_count
        z = length_m * layer / length_count
        amplitude_m = 0.0
        if imperfection_m > 0 && z <= fold_length_m
            amplitude_m = imperfection_m * sinpi(z / fold_length_m)
        end
        for (position, point) in enumerate(ring)
            node = layer * ring_size + position
            nodes_m[1, node] = point.x + amplitude_m * point.shift_x
            nodes_m[2, node] = point.y + amplitude_m * point.shift_y
            nodes_m[3, node] = z
        end
    end

    quads = zeros(Int, 4, ring_size * length_count)
    element = 0
    for layer in 0:length_count-1
        for position in 1:ring_size
            next_position = position == ring_size ? 1 : position + 1
            element += 1
            quads[1, element] = layer * ring_size + position
            quads[2, element] = layer * ring_size + next_position
            quads[3, element] = (layer + 1) * ring_size + next_position
            quads[4, element] = (layer + 1) * ring_size + position
        end
    end
    return ShellMesh(nodes_m, quads)
end
