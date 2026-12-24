# 막대 요소를 보 이론의 값과 견준다.
using LinearAlgebra
using NuriCore
using NuriThin3D
using NuriSolid3D: LinearElastic

const BEAM_STEEL = LinearElastic(200e9, 0.3; density_kg_m3=7800.0)

# 방향이 비스듬한 외팔보: 끝에 힘 `force`를 단면의 축으로 준다.
function tilted_cantilever(section, force_local, torque_local; divisions=nothing, along=(1.0, 2.0, 2.0) ./ 3, length_m=1.5, up=(0.0, 0.0, 1.0))
    stop = along .* length_m
    axes = NuriThin3D.beam_axes((0.0, 0.0, 0.0), stop, up)
    to_global(values) = Tuple(transpose(axes) * collect(values))
    model = ThinModel([(0.0, 0.0, 0.0), stop]; beams=[BeamPart("arm", [(1, 2)], section, BEAM_STEEL; up=up)], supports=[PointSupport([1])],
                      point_loads=[PointLoad([2], to_global(force_local); torque_n_m=to_global(torque_local))])
    solution = solve_thin(model; mesh=thin_mesh(model; element_size_m=divisions === nothing ? nothing : length_m / divisions))
    return solution, axes * collect(node_displacement(solution, 2)), axes * collect(node_rotation(solution, 2))
end

@testset "단면의 값" begin
    square = rectangle_section(0.02, 0.02)
    @test square.torsion_constant_m4 ≈ 0.140577 * 0.02^4 rtol = 1e-5
    flat = rectangle_section(0.1, 0.01)
    @test flat.torsion_constant_m4 ≈ 0.1 * 0.01^3 / 3 * (1 - 0.63 * 0.1) rtol = 1e-3
    @test rectangle_section(0.01, 0.1).torsion_constant_m4 == flat.torsion_constant_m4
    pipe = pipe_section(0.05, 0.002)
    @test pipe.area_m2 ≈ pi * 0.048 * 0.002
    @test pipe.torsion_constant_m4 ≈ 2 * pipe.second_moment_y_m4
    # 네모를 비틀 때의 가장 큰 전단 응력 (Timoshenko–Goodier 표: 정사각형 T / (0.208 c³), a/c = 10이면 T / (0.312 a c²))
    twist = MemberForces(0, 0, 0, 10.0, 0, 0)
    @test section_stress(square, twist, 0.0, 0.01)[2] ≈ 10 / (0.208 * 0.02^3) rtol = 2e-3
    @test section_stress(square, twist, 0.01, 0.0)[2] ≈ section_stress(square, twist, 0.0, 0.01)[2] rtol = 1e-3
    @test section_stress(flat, twist, 0.0, 0.005)[2] ≈ 10 / (0.312 * 0.1 * 0.01^2) rtol = 2e-3
    @test largest_section_stress(circle_section(0.02), twist) ≈ sqrt(3) * 16 * 10 / (pi * 0.02^3)
    # 얇은 관을 가로로 자르는 힘: 2 V / A
    @test section_stress(pipe, MemberForces(0, 0, 100.0, 0, 0, 0), 0.025, 0.0)[2] ≈ 200 / pipe.area_m2
    @test_throws ArgumentError pipe_section(0.02, 0.01)
end

@testset "비스듬한 외팔보의 끝: 요소 수와 무관하게 정확하다" begin
    section = rectangle_section(0.03, 0.05)
    E, G, L = 200e9, 200e9 / 2.6, 1.5
    force, torque = (3e4, 200.0, -500.0), (40.0, 0.0, 0.0)
    kappa_area = shear_factor(section, 0.3) * section.area_m2
    for divisions in (1, 2, 7)
        solution, displacement, rotation = tilted_cantilever(section, force, torque; divisions=divisions)
        @test displacement[1] ≈ force[1] * L / (E * section.area_m2)
        @test displacement[2] ≈ force[2] * (L^3 / (3 * E * section.second_moment_z_m4) + L / (G * kappa_area))
        @test displacement[3] ≈ force[3] * (L^3 / (3 * E * section.second_moment_y_m4) + L / (G * kappa_area))
        @test rotation[1] ≈ torque[1] * L / (G * section.torsion_constant_m4)
        @test rotation[3] ≈ force[2] * L^2 / (2 * E * section.second_moment_z_m4)
        root = beam_end_forces(solution, 1)[1]
        @test root.normal_n ≈ force[1]
        @test root.torsion_n_m ≈ torque[1]
        # 위 (z > 0)로 미는 힘은 아래쪽을 당긴다. 여기서는 아래로 누르므로 위쪽이 당겨진다.
        @test section_stress(section, root, 0.0, 0.025)[1] ≈ force[1] / section.area_m2 + 500 * L * 0.025 / section.second_moment_y_m4
        reaction = only(support_reactions(solution))
        @test collect(reaction.force_n) ≈ -collect(only(solution.model.point_loads).force_n)
    end
end

@testset "고른 하중과 자기 무게" begin
    section = circle_section(0.04)
    model = ThinModel([(0, 0, 0), (2, 0, 0)]; beams=[BeamPart("bar", [(1, 2)], section, BEAM_STEEL)],
                      supports=[PointSupport([1]), PointSupport([2])], gravity_m_s2=(0, 0, -9.81))
    solution = solve_thin(model)
    weight_n_m = 7800 * section.area_m2 * 9.81
    # 양 끝을 고정한 보: 가운데의 처짐 q L⁴ / (384 E I) + q L² / (8 κ G A), 끝의 모멘트 q L² / 12
    middle = findfirst(point -> isapprox(point[1], 1.0), solution.mesh.coordinates_m)
    shear = weight_n_m * 4 / (8 * shear_factor(section, 0.3) * section.area_m2 * 200e9 / 2.6)
    @test -node_displacement(solution, middle)[3] ≈ weight_n_m * 16 / (384 * 200e9 * section.second_moment_y_m4) + shear
    @test abs(beam_end_forces(solution, 1)[1].bending_y_n_m) ≈ weight_n_m * 4 / 12
    @test sum(reaction.force_n[3] for reaction in support_reactions(solution)) ≈ 2 * weight_n_m
    given = ThinModel(model.points; beams=model.beams, supports=model.supports, beam_loads=[BeamLoad("bar", (0, 0, -weight_n_m))])
    @test solve_thin(given).u ≈ solution.u
end

@testset "핀으로 이은 트러스" begin
    # 길이 1의 두 막대가 45도로 만나는 점을 아래로 당긴다. 막대의 힘은 P / √2, 처짐은 P L / (E A).
    section = circle_section(0.01)
    corner = sqrt(0.5)
    points = [(-corner, 0.0, corner), (corner, 0.0, corner), (0.0, 0.0, 0.0)]
    held = [PointSupport([1, 2]), PointSupport([3], (nothing, 0.0, nothing, nothing, nothing, nothing))]
    bars = [BeamPart("bars", [(1, 3), (2, 3)], section, BEAM_STEEL; pinned=true)]
    solution = solve_thin(ThinModel(points; beams=bars, supports=held, point_loads=[PointLoad([3], (0, 0, -1000.0))]))
    @test node_displacement(solution, 3)[3] ≈ -1000 / (200e9 * section.area_m2)
    @test beam_end_forces(solution, 1)[1].normal_n ≈ 1000 / sqrt(2)
    @test length(solution.mesh.beams) == 2
    # 옆 (y)으로는 아무것도 버티지 못한다. 힘이 없으면 움직이지 않으므로 풀고, 힘이 있으면 오류다.
    planar(force) = solve_thin(ThinModel(points; beams=bars, supports=held[1:1], point_loads=[PointLoad([3], force)]))
    @test planar((0, 0, -1000.0)).u ≈ solution.u
    @test_throws "nothing carries" planar((0, 1.0, 0))
    # 핀으로만 이은 네모는 찌그러진다.
    square = [(0, 0, 0), (0, 0, 1), (1, 0, 1), (1, 0, 0)]
    @test_throws "can move" solve_thin(ThinModel(square; beams=[BeamPart("bars", [(1, 2), (2, 3), (3, 4)], section, BEAM_STEEL; pinned=true)],
                                                 supports=[PointSupport([1, 4])], point_loads=[PointLoad([2], (1.0, 0, 0))]))
    @test_throws "nothing carries" solve_thin(ThinModel(points; beams=bars, supports=held, point_loads=[PointLoad([3], (0, 0, 0); torque_n_m=(1, 0, 0))]))
    # 뒤집어 누르면 좌굴 하중 π² E I / L²과 견준다.
    pushed = solve_thin(ThinModel(points; beams=bars, supports=held, point_loads=[PointLoad([3], (0, 0, 1000.0))]))
    check = first(column_checks(pushed))
    @test check.compression_n ≈ 1000 / sqrt(2)
    @test check.critical_n ≈ pi^2 * 200e9 * section.second_moment_y_m4
end

@testset "막대의 중간에 놓인 점" begin
    section = circle_section(0.02)
    # 점 3은 막대 1-2의 가운데다. 가로 막대가 거기에 붙는다.
    points = [(0, 0, 0), (2, 0, 0), (1, 0, 0), (1, 1, 0)]
    joined = ThinModel(points; beams=[BeamPart("main", [(1, 2)], section, BEAM_STEEL), BeamPart("side", [(3, 4)], section, BEAM_STEEL)],
                       supports=[PointSupport([1, 2])], point_loads=[PointLoad([4], (0, 0, -10.0))])
    mesh = thin_mesh(joined)
    @test mesh.members == [(1, 3), (3, 2), (3, 4)]
    @test node_displacement(solve_thin(joined), 4)[3] < node_displacement(solve_thin(joined), 3)[3] < 0
    # 하중만 있는 점은 기둥의 길이를 줄이지 않는다.
    column = ThinModel(points[1:3]; beams=[BeamPart("main", [(1, 2)], section, BEAM_STEEL)],
                       supports=[PointSupport([1]), PointSupport([2], (nothing, 0.0, 0.0, 0.0, 0.0, 0.0))], point_loads=[PointLoad([3], (-10.0, 0, 0))])
    @test thin_mesh(column).members == [(1, 2)]
    @test only(column_checks(solve_thin(column))).critical_n ≈ pi^2 * 200e9 * section.second_moment_y_m4 / 4
end

@testset "잘못된 모델" begin
    section = circle_section(0.02)
    beam = BeamPart("bar", [(1, 2)], section, LinearElastic(200e9, 0.3))
    @test_throws ArgumentError ThinModel([(0, 0, 0), (1, 0, 0)]; beams=[BeamPart("bar", [(1, 3)], section, BEAM_STEEL)])
    @test_throws "density" ThinModel([(0, 0, 0), (1, 0, 0)]; beams=[beam], gravity_m_s2=(0, 0, -9.81))
    @test_throws "can move" solve_thin(ThinModel([(0, 0, 0), (1, 0, 0)]; beams=[beam], point_loads=[PointLoad([2], (1, 0, 0))]))
    @test_throws "two different" solve_thin(ThinModel([(0, 0, 0), (1, 0, 0)]; beams=[beam], supports=[PointSupport([1]), PointSupport([1], (1.0, 0, 0, 0, 0, 0))]))
end
