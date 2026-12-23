# 부품 하나가 움직이지 않는 벽에 부딪히는 문제다. 각관과 STEP 부품이 같은 형을 쓴다.

"""
    WallImpact

부품이 −z 방향으로 날아가 강체 벽 (z = 0)에 부딪힌다. 처음 운동 에너지는 E₀ = (M + ρ V) v² / 2다.
`box_tube_impact`나 `part_impact`로 만든다.

- `mesh`: `CrashMesh`. 가장 낮은 절점이 z = 0에 있다.
- `material`, `speed_m_s`, `friction`: `PowerLawPlastic`, 충돌 속도, 벽과 부품 사이와 부품끼리의 마찰 계수.
- `mass_kg`, `mass_nodes`: 단 질량 M과 그것을 단 절점. 이 절점은 강체로 묶이고 z 방향으로만 움직인다. 없으면 0과 빈 목록이다.
- `element_size_m`, `frame_count`: 요소 크기, 첫 구간에서 저장할 장면 수.
- `end_time_s`, `continue_until_stopped`: 첫 구간을 끝낼 시각. 참이면 부품이 멈출 때까지 같은 길이의 구간을 이어 푼다.
- `length_m`: 충돌 방향의 길이.
- `theory_force_N`: 이론식의 평균 힘 (각관만). 없으면 `nothing`.
"""
struct WallImpact
    mesh::CrashMesh
    material::PowerLawPlastic
    mass_kg::Float64
    mass_nodes::Vector{Int}
    speed_m_s::Float64
    friction::Float64
    element_size_m::Float64
    end_time_s::Float64
    continue_until_stopped::Bool
    frame_count::Int
    length_m::Float64
    theory_force_N::Union{Nothing, Float64}
end

function check_positive(; values...)
    for (name, value) in values
        if !isfinite(value) || value <= 0
            throw(ArgumentError("$(name) must be positive and finite, got $(value)"))
        end
    end
end

function check_impact_options(friction, frame_count)
    if friction < 0
        throw(ArgumentError("friction must not be negative"))
    end
    if frame_count < 1
        throw(ArgumentError("frame_count must be at least 1"))
    end
end

"""
    box_tube_impact(; width_m, height_m, length_m, thickness_m, material, mass_kg, speed_m_s, element_size_m, end_time_s, ...) -> WallImpact

뒤 끝에 질량을 단 각관이 축 방향으로 벽에 부딪히는 문제다. E₀ = (M + ρ t A) v² / 2.

# 인자
- `width_m`, `height_m`, `length_m`, `thickness_m`: x 폭, y 폭 (판 가운데 면 기준), 길이, 판 두께.
- `friction` (기본 0.2), `frame_count` (기본 30), `continue_until_stopped` (기본 거짓).
- `imperfection_m`: 앞 끝에 넣는 처음 휨 (기본 두께의 0.2배). 접히는 자리를 정한다.
"""
function box_tube_impact(; width_m, height_m, length_m, thickness_m, material, mass_kg, speed_m_s, element_size_m,
                         end_time_s, friction=0.2, imperfection_m=0.2 * thickness_m, frame_count=30,
                         continue_until_stopped=false)
    check_positive(width=width_m, height=height_m, length=length_m, thickness=thickness_m, mass=mass_kg,
                   speed=speed_m_s, element_size=element_size_m, end_time=end_time_s)
    check_impact_options(friction, frame_count)
    if thickness_m > min(width_m, height_m) / 5
        throw(ArgumentError("thickness must be at most 1/5 of the smaller width; thicker walls need solid elements"))
    end
    if element_size_m > min(width_m, height_m) / 3
        throw(ArgumentError("element_size must be at most 1/3 of the smaller width; coarser walls cannot fold"))
    end
    if imperfection_m < 0
        throw(ArgumentError("imperfection must not be negative"))
    end
    # 휨은 접힘 하나의 길이 안에 넣는다. 짧은 관에서는 관 길이를 넘지 않게 한다.
    mean_width_m = (width_m + height_m) / 2
    fold_length_m = min(box_tube_fold_length(mean_width_m, thickness_m), length_m)
    mesh = box_tube_mesh(width_m, height_m, length_m, element_size_m, thickness_m;
                         imperfection_m=imperfection_m, fold_length_m=fold_length_m)
    rear_nodes = findall(z -> z > length_m * (1 - 1e-9), mesh.nodes_m[3, :])
    theory_force_N = box_tube_mean_crush_force(mean_flow_stress(material), mean_width_m, thickness_m)
    return WallImpact(mesh, material, mass_kg, rear_nodes, speed_m_s, friction, element_size_m, end_time_s,
                      continue_until_stopped, frame_count, length_m, theory_force_N)
end

"""
    part_impact(mesh, material; direction, speed_m_s, element_size_m, end_time_s, mass_kg=0, mass_nodes=Int[], ...) -> WallImpact

부품이 `direction`으로 날아가 그 방향에 수직인 벽에 부딪히는 문제다. E₀ = (M + ρ V) v² / 2.
`direction`이 −z가 되도록 격자를 돌리고, 가장 앞의 절점이 z = 0에 오게 옮긴다.
셸이면 앞 끝의 `fold_length_m` 안에 크기 `imperfection_m`의 처음 휨을 넣는다 (`front_imperfection`).
"""
function part_impact(mesh::CrashMesh, material::PowerLawPlastic; direction, speed_m_s, element_size_m, end_time_s,
                     mass_kg=0.0, mass_nodes=Int[], friction=0.2, frame_count=30, continue_until_stopped=false,
                     imperfection_m=0.0, fold_length_m=0.0)
    check_positive(speed=speed_m_s, element_size=element_size_m, end_time=end_time_s)
    check_impact_options(friction, frame_count)
    if mass_kg < 0
        throw(ArgumentError("mass must not be negative"))
    end
    if (mass_kg > 0) != !isempty(mass_nodes)
        throw(ArgumentError("a mass needs the nodes that carry it, and the nodes need a mass"))
    end
    nodes_m = wall_frame_rotation(direction) * mesh.nodes_m
    nodes_m[3, :] .-= minimum(nodes_m[3, :])
    moved = CrashMesh(nodes_m, mesh.quads, mesh.triangles, mesh.tetrahedra, mesh.quad_section, mesh.triangle_section,
                      mesh.thicknesses_m)
    if imperfection_m < 0 || (imperfection_m > 0 && fold_length_m <= 0)
        throw(ArgumentError("imperfection must not be negative, and it needs a positive fold_length_m"))
    end
    moved = front_imperfection(moved, imperfection_m, fold_length_m)
    return WallImpact(moved, material, mass_kg, collect(Int, mass_nodes), speed_m_s, friction, element_size_m, end_time_s,
                      continue_until_stopped, frame_count, maximum(nodes_m[3, :]), nothing)
end

"""
    wall_frame_rotation(direction) -> 3 × 3 행렬

충돌 방향을 −z로 돌리는 회전 R이다: R d / |d| = (0, 0, −1), RᵀR = I, det R = 1. d = (0, 0, −1)이면 R = I다.
"""
function wall_frame_rotation(direction)
    length_of_direction = sqrt(sum(abs2, direction))
    if length(direction) != 3 || !isfinite(length_of_direction) || length_of_direction == 0
        throw(ArgumentError("direction must be a nonzero vector of 3 numbers, got $(direction)"))
    end
    up = -collect(Float64, direction) ./ length_of_direction
    # up과 가장 덜 나란한 좌표축에서 up 성분을 빼서 첫 축을 만든다.
    axis = zeros(3)
    axis[argmin(abs.(up))] = 1.0
    first_axis = axis - sum(axis .* up) .* up
    first_axis ./= sqrt(sum(abs2, first_axis))
    second_axis = cross_product(up, first_axis)
    return permutedims(hcat(first_axis, second_axis, up))
end

"""
    impact_mass(problem) -> kg

움직이는 전체 질량 M + ρ V다.
"""
impact_mass(problem::WallImpact) = problem.mass_kg + problem.material.density_kg_m3 * material_volume(problem.mesh)

"""
    initial_kinetic_energy(problem) -> J

E₀ = (M + ρ V) v² / 2다.
"""
initial_kinetic_energy(problem::WallImpact) = impact_mass(problem) * problem.speed_m_s^2 / 2

# 찌그러짐을 재는 절점: 단 질량의 중심 절점 (격자 뒤에 덧붙임), 없으면 벽에서 가장 먼 절점.
function tracked_node(problem::WallImpact)
    return isempty(problem.mass_nodes) ? argmax(problem.mesh.nodes_m[3, :]) : node_count(problem.mesh) + 1
end
