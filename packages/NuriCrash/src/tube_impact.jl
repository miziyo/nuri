# 뒤 끝에 무거운 물체를 단 각관이 움직이지 않는 벽에 부딪히는 문제다.

"""
    TubeImpact(; width_m, height_m, length_m, thickness_m, material, mass_kg, speed_m_s, element_size_m, end_time_s, ...)

각관이 −z 방향으로 날아가 강체 벽 (z = 0)에 부딪힌다. 뒤 끝 고리는 강체이고, 질량 `mass_kg`인 물체를 달고
z 방향으로만 움직인다. 처음 운동 에너지는 E₀ = (M + ρ t A) v² / 2다.

# 인자
- `width_m`, `height_m`, `length_m`, `thickness_m`: 관의 x 폭, y 폭 (판 가운데 면 기준), 길이, 판 두께.
- `material`: `PowerLawPlastic`.
- `mass_kg`, `speed_m_s`: 뒤에 단 질량과 충돌 속도.
- `friction`: 벽과 관, 관과 관 사이의 마찰 계수 (기본 0.2).
- `element_size_m`, `end_time_s`: 요소 크기와 해석을 끝낼 시각.
- `imperfection_m`: 앞 끝에 넣는 처음 휨 (기본 두께의 0.2배). 접히는 자리를 정한다.
- `frame_count`: 저장할 장면 수 (기본 30).
"""
struct TubeImpact
    width_m::Float64
    height_m::Float64
    length_m::Float64
    thickness_m::Float64
    material::PowerLawPlastic
    mass_kg::Float64
    speed_m_s::Float64
    friction::Float64
    element_size_m::Float64
    end_time_s::Float64
    imperfection_m::Float64
    frame_count::Int
    mesh::ShellMesh
end

function TubeImpact(; width_m, height_m, length_m, thickness_m, material, mass_kg, speed_m_s,
                    element_size_m, end_time_s, friction=0.2, imperfection_m=0.2 * thickness_m, frame_count=30)
    for (name, value) in (("width", width_m), ("height", height_m), ("length", length_m), ("thickness", thickness_m),
                          ("mass", mass_kg), ("speed", speed_m_s), ("element_size", element_size_m), ("end_time", end_time_s))
        if !isfinite(value) || value <= 0
            throw(ArgumentError("$(name) must be positive and finite, got $(value)"))
        end
    end
    if thickness_m > min(width_m, height_m) / 5
        throw(ArgumentError("thickness must be at most 1/5 of the smaller width; thicker walls need solid elements"))
    end
    if element_size_m > min(width_m, height_m) / 3
        throw(ArgumentError("element_size must be at most 1/3 of the smaller width; coarser walls cannot fold"))
    end
    if friction < 0 || imperfection_m < 0
        throw(ArgumentError("friction and imperfection must not be negative"))
    end
    if frame_count < 1
        throw(ArgumentError("frame_count must be at least 1"))
    end
    # 휨은 접힘 하나의 길이 안에 넣는다. 짧은 관에서는 관 길이를 넘지 않게 한다.
    fold_length_m = min(box_tube_fold_length((width_m + height_m) / 2, thickness_m), length_m)
    mesh = box_tube_mesh(width_m, height_m, length_m, element_size_m;
                         imperfection_m=imperfection_m, fold_length_m=fold_length_m)
    return TubeImpact(width_m, height_m, length_m, thickness_m, material, mass_kg, speed_m_s, friction,
                      element_size_m, end_time_s, imperfection_m, frame_count, mesh)
end

"""
    tube_impact_mass(problem) -> kg

움직이는 전체 질량 M + ρ t A다.
"""
function tube_impact_mass(problem::TubeImpact)
    return problem.mass_kg + problem.material.density_kg_m3 * problem.thickness_m * mesh_area(problem.mesh)
end

"""
    initial_kinetic_energy(problem) -> J

E₀ = (M + ρ t A) v² / 2다.
"""
initial_kinetic_energy(problem::TubeImpact) = tube_impact_mass(problem) * problem.speed_m_s^2 / 2

# 이론식으로 어림한 평균 힘 (N). 직사각 단면은 폭의 평균을 쓴다.
function theory_mean_force(problem::TubeImpact)
    mean_width_m = (problem.width_m + problem.height_m) / 2
    return box_tube_mean_crush_force(mean_flow_stress(problem.material), mean_width_m, problem.thickness_m)
end

# 이론식의 평균 힘이 처음 운동 에너지를 모두 흡수하는 거리 (m): δ = E₀ / P_m
theory_crush_distance(problem::TubeImpact) = initial_kinetic_energy(problem) / theory_mean_force(problem)
