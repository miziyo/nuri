# 충돌 해석의 격자와, 각관의 셸 격자를 만드는 함수다. 셸의 절점은 판 두께의 가운데 면 위에 있다.

"""
    CrashMesh(nodes_m, quads, triangles, tetrahedra, quad_section, triangle_section, thicknesses_m)

셸 (사각형, 삼각형)이나 솔리드 (절점 10개 사면체) 격자다. 둘 가운데 하나만 쓴다.

# 인자
- `nodes_m`: 절점 좌표 (m), 크기 3 × 절점 수.
- `quads`, `triangles`, `tetrahedra`: 요소마다 절점 번호 (1부터). 행의 수는 4, 3, 10이다.
  사면체의 변 가운데 절점 순서는 12, 23, 31, 14, 24, 34다.
- `quad_section`, `triangle_section`: 셸 요소마다 두께 번호.
- `thicknesses_m`: 두께 번호마다 판 두께 (m). 솔리드이면 비어 있다.
"""
struct CrashMesh
    nodes_m::Matrix{Float64}
    quads::Matrix{Int}
    triangles::Matrix{Int}
    tetrahedra::Matrix{Int}
    quad_section::Vector{Int}
    triangle_section::Vector{Int}
    thicknesses_m::Vector{Float64}
end

"""
    shell_mesh(nodes_m, quads, thickness_m) -> CrashMesh

두께가 한 가지인 사각형 셸 격자다.
"""
shell_mesh(nodes_m::Matrix{Float64}, quads::Matrix{Int}, thickness_m::Real) =
    CrashMesh(nodes_m, quads, zeros(Int, 3, 0), zeros(Int, 10, 0), ones(Int, size(quads, 2)), Int[], [Float64(thickness_m)])

"""
    solid_tetra_mesh(nodes_m, tetrahedra) -> CrashMesh

절점 10개 사면체의 솔리드 격자다.
"""
solid_tetra_mesh(nodes_m::Matrix{Float64}, tetrahedra::Matrix{Int}) =
    CrashMesh(nodes_m, zeros(Int, 4, 0), zeros(Int, 3, 0), tetrahedra, Int[], Int[], Float64[])

# 절점만 바꾼 같은 격자
with_nodes(mesh::CrashMesh, nodes_m::Matrix{Float64}) =
    CrashMesh(nodes_m, mesh.quads, mesh.triangles, mesh.tetrahedra, mesh.quad_section, mesh.triangle_section, mesh.thicknesses_m)

"""
    node_count(mesh) -> Int

격자의 절점 수 N이다.
"""
node_count(mesh::CrashMesh) = size(mesh.nodes_m, 2)

"""
    element_count(mesh) -> Int

격자의 요소 수 (사각형 + 삼각형 + 사면체)다.
"""
element_count(mesh::CrashMesh) = size(mesh.quads, 2) + size(mesh.triangles, 2) + size(mesh.tetrahedra, 2)

"""
    is_shell(mesh) -> Bool

셸 격자이면 참, 솔리드 격자이면 거짓이다.
"""
is_shell(mesh::CrashMesh) = !isempty(mesh.thicknesses_m)

cross_product(a, b) = [a[2] * b[3] - a[3] * b[2], a[3] * b[1] - a[1] * b[3], a[1] * b[2] - a[2] * b[1]]

# 넓이 벡터 (바깥 법선 × 넓이, m²). 사각형은 대각선으로 구한다: d₁ × d₂ / 2.
function shell_area_vector(nodes_m::AbstractMatrix, corners)
    first_corner = nodes_m[:, corners[1]]
    if length(corners) == 3
        return cross_product(nodes_m[:, corners[2]] - first_corner, nodes_m[:, corners[3]] - first_corner) ./ 2
    end
    return cross_product(nodes_m[:, corners[3]] - first_corner, nodes_m[:, corners[4]] - nodes_m[:, corners[2]]) ./ 2
end

# 사면체의 부피 (m³): (x₂ − x₁) · ((x₃ − x₁) × (x₄ − x₁)) / 6. 뒤집힌 요소는 음수다.
function tetrahedron_volume(nodes_m::AbstractMatrix, corners)
    first_corner = nodes_m[:, corners[1]]
    normal = cross_product(nodes_m[:, corners[2]] - first_corner, nodes_m[:, corners[3]] - first_corner)
    return sum(normal .* (nodes_m[:, corners[4]] - first_corner)) / 6
end

# 격자가 차지하는 재료의 부피 (m³): 셸은 Σ t A, 솔리드는 Σ V.
function material_volume(mesh::CrashMesh)
    volume_m3 = 0.0
    for (elements, sections) in ((mesh.quads, mesh.quad_section), (mesh.triangles, mesh.triangle_section))
        for element in axes(elements, 2)
            area_vector = shell_area_vector(mesh.nodes_m, elements[:, element])
            volume_m3 += mesh.thicknesses_m[sections[element]] * sqrt(sum(abs2, area_vector))
        end
    end
    for element in axes(mesh.tetrahedra, 2)
        volume_m3 += tetrahedron_volume(mesh.nodes_m, mesh.tetrahedra[1:4, element])
    end
    return volume_m3
end

"""
    box_tube_mesh(width_m, height_m, length_m, element_size_m, thickness_m; imperfection_m=0, fold_length_m=0) -> CrashMesh

z축 방향으로 놓인 각관이다. 앞 끝은 z = 0, 뒤 끝은 z = `length_m`이고 단면 중심은 z축 위에 있다.
절점은 z가 작은 고리부터 차례로 번호를 매긴다. 요소 크기는 변마다 정수 개로 나뉘게 맞춘다.

`imperfection_m`이 0보다 크면 앞 끝에서 `fold_length_m` 안의 벽을 a sin(π z / fold_length) cos(π s / 변)만큼 휜다.
x 방향 벽은 밖으로, y 방향 벽은 안으로 휘어서 첫 접힘이 앞 끝에서 시작한다. 모서리는 움직이지 않는다.
"""
function box_tube_mesh(width_m::Real, height_m::Real, length_m::Real, element_size_m::Real,
                       thickness_m::Real; imperfection_m::Real=0.0, fold_length_m::Real=0.0)
    if min(width_m, height_m, length_m, element_size_m, thickness_m) <= 0
        throw(ArgumentError("box tube width, height, length, element size and thickness must be positive"))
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
    return shell_mesh(nodes_m, quads, thickness_m)
end
