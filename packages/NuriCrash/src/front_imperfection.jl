# 셸 부품의 앞 끝에 작은 처음 휨을 넣는다. 완전히 곧은 판은 실제 부품과 다른 모양으로 접혀 힘이 크게 나온다.
# 각관의 `box_tube_mesh`와 같은 모양이 되게 만든 일반형이다: 이웃한 벽이 번갈아 밖과 안으로 휜다.

"""
    front_imperfection(mesh, imperfection_m, fold_length_m) -> CrashMesh

z = 0 (벽)에서 `fold_length_m` 안의 절점을 법선 방향으로 a sin(π z / λ) g만큼 옮긴다. a는 가장 큰 휨이다.

g는 벽이 향한 각 φ로 정한다: g = cos 2(φ − θ), θ = arg(Σ A e^{4iφ}) / 4. A는 요소의 넓이다.
사각 단면에서는 마주 보는 두 벽이 밖으로 (g = 1), 다른 두 벽이 안으로 (g = −1) 휘고, 모서리는 0이다.
원형 단면에서는 타원 모양이 된다. 벽에 나란한 판 (법선이 z 방향)은 움직이지 않는다.
"""
function front_imperfection(mesh::CrashMesh, imperfection_m::Real, fold_length_m::Real)
    if !is_shell(mesh) || imperfection_m == 0
        return mesh
    end
    elements = [[mesh.quads[:, element] for element in axes(mesh.quads, 2)];
                [mesh.triangles[:, element] for element in axes(mesh.triangles, 2)]]
    area_vectors = [shell_area_vector(mesh.nodes_m, corners) for corners in elements]

    # 네 방향으로 되풀이되는 각의 평균으로 단면의 기준 방향 θ를 찾는다.
    fourfold = sum(hypot(area[1], area[2]) * cis(4 * atan(area[2], area[1])) for area in area_vectors)
    reference_angle = angle(fourfold) / 4

    node_total = node_count(mesh)
    normals = zeros(3, node_total)
    pattern = zeros(node_total)
    weights = zeros(node_total)
    for (corners, area) in zip(elements, area_vectors)
        horizontal_m2 = hypot(area[1], area[2])
        for node in corners
            normals[:, node] += area
            pattern[node] += horizontal_m2 * cos(2 * (atan(area[2], area[1]) - reference_angle))
            weights[node] += sqrt(sum(abs2, area))
        end
    end
    pattern ./= max.(weights, eps())
    pattern = smooth_over_elements(pattern, elements, IMPERFECTION_SMOOTHING_STEPS)

    in_front = findall(<(fold_length_m), mesh.nodes_m[3, :])
    largest = maximum(abs, pattern[in_front]; init=0.0)
    if largest < 1e-6
        return mesh
    end
    nodes_m = copy(mesh.nodes_m)
    for node in in_front
        length_m2 = sqrt(sum(abs2, normals[:, node]))
        if length_m2 > 0
            shift_m = imperfection_m * sinpi(mesh.nodes_m[3, node] / fold_length_m) * pattern[node] / largest
            nodes_m[:, node] += shift_m / length_m2 * normals[:, node]
        end
    end
    return CrashMesh(nodes_m, mesh.quads, mesh.triangles, mesh.tetrahedra, mesh.quad_section, mesh.triangle_section,
                     mesh.thicknesses_m)
end

# 모서리에서 부호가 갑자기 바뀌지 않게 고르는 횟수. 요소 약 3개에 걸쳐 0에서 1로 바뀐다.
const IMPERFECTION_SMOOTHING_STEPS = 8

# 절점 값을 요소의 평균으로, 다시 절점의 평균으로 바꾸는 일을 되풀이한다.
function smooth_over_elements(values, elements, step_total::Integer)
    for _ in 1:step_total
        sums = zero(values)
        counts = zero(values)
        for corners in elements
            average = sum(values[corners]) / length(corners)
            sums[corners] .+= average
            counts[corners] .+= 1
        end
        values = sums ./ max.(counts, 1)
    end
    return values
end
