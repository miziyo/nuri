# 볼트 조임: 축과 자를 자리 찾기, 조인 힘, 하중 단계, 되돌리는 하중의 마찰, 케이스 파일을 검사한다.
module BoltTest

using LinearAlgebra
using NuriCore
using NuriGeometry
using NuriSolid3D
using Test

const STEEL = LinearElastic(200e9, 0.3; density_kg_m3=7800.0)
const FORCE_N = 20e3

# 원점에서 축을 따라 놓인 원통 (자리와 반지름은 mm).
disc(axis, radius, low, high) = Cylinder(Tuple(axis .* ((low + high) / 2000)), Tuple(axis), radius / 1000, (high - low) / 1000)

# 머리와 너트가 있는 볼트와 그 사이의 관. 고정이 없다.
function free_joint(axis, h; head_kind=:friction)
    bolt = ShapeUnion([disc(axis, 5, -6, 26), disc(axis, 9, -6, 0), disc(axis, 9, 20, 26)])
    tube = ShapeDifference(disc(axis, 12, 0, 20), disc(axis, 6, -5, 25))
    parts = [SolidPart(name, SolidProblem(solid_mesh(shape, h), STEEL; allow_free=true)) for (name, shape) in (("bolt", bolt), ("tube", tube))]
    coefficient = head_kind == :friction ? 0.2 : 0.0
    return parts, [find_contact(parts, 1, 2; kind=head_kind, friction_coefficient=coefficient, search_distance_m=1e-4, gap_tolerance_m=1e-6)]
end

@testset "볼트 조임" begin
    # 머리 밑면 141 mm²와, 나사 원통이 축에 수직인 두 방향으로 갖는 넓이 141 mm²가 같다. 두 쌍을 더해서 보면 축이 사라진다.
    @testset "머리와 나사의 넓이가 같은 볼트의 축" begin
        axis = [0.0, 0.0, 1.0]
        shapes = ("bolt" => ShapeUnion([disc(axis, 5, -9, 26), disc(axis, 9, 20, 26)]),
                  "tube" => ShapeDifference(disc(axis, 12, 0, 20), disc(axis, 6, -5, 25)),
                  "nut" => ShapeDifference(disc(axis, 9, -9, 0), disc(axis, 5, -10, 5)))
        parts = [SolidPart(name, SolidProblem(solid_mesh(shape, 0.003), STEEL; allow_free=true)) for (name, shape) in shapes]
        contact(b, kind) = find_contact(parts, 1, b; kind=kind, friction_coefficient=kind == :friction ? 0.2 : 0.0, search_distance_m=1e-4, gap_tolerance_m=1e-6)
        section = bolt_section(parts, [contact(2, :friction), contact(3, :bonded)], 1; force_n=FORCE_N)
        @test collect(section.axis) ≈ axis atol = 0.01
        @test 0.0 < section.position_m < 0.02
    end

    @testset "기울어진 볼트: 축, 자리, 조인 힘" begin
        axis = [1.0, 2.0, 2.0] ./ 3
        parts, pairs = free_joint(axis, 0.004)
        section = bolt_section(parts, pairs, 1; force_n=FORCE_N)
        @test collect(section.axis) ≈ axis atol = 0.01
        @test section.position_m ≈ 0.01 rtol = 0.05
        history = solve_contact_history(parts, pairs; bolts=[section])
        @test history.load_factors == [0.0, 1.0]
        # 하중이 없으므로 두 단계의 힘이 같다.
        @test all(forces -> forces[1] ≈ FORCE_N, history.bolt_forces_n)
        @test only(history.shortenings_m) > 0
        # 볼트 허리의 늘어난 비율은 F / (E A)다. 변위에는 조인 길이가 들어 있으므로 도로 더한다.
        bolt, tube = history.steps[1].solutions
        along(solution, position) = dot(collect(displacement_at(solution, Tuple(position))), axis)
        stretch = [along(bolt, axis .* position_m) for position_m in (0.007, 0.013)]
        @test (stretch[2] - stretch[1] + only(history.shortenings_m)) / 0.006 ≈ FORCE_N / (200e9 * pi * 0.005^2) rtol = 0.03
        # 머리와 너트는 눌린 관과 함께 움직인다 (겹침은 조인 길이의 1%보다 작다). 가장 큰 변위도 이 변위에서 찾는다.
        side = 0.0075 .* normalize(cross(axis, [0.0, 0.0, 1.0]))
        for end_m in (0.0, 0.02)
            @test along(bolt, axis .* end_m .+ side) ≈ along(tube, axis .* end_m .+ side) atol = 0.01 * only(history.shortenings_m)
        end
        size_m, place = max_displacement(bolt)
        @test norm(displacement_at(bolt, place)) ≈ size_m rtol = 1e-6
        # 표면의 값과 절점의 값도 같은 변위다.
        head = Tuple(axis .* 0.026)
        @test all(isapprox.(sample_surface(SurfaceSampler(bolt), head, Tuple(axis))[1], displacement_at(bolt, head); atol=1e-9))
        @test maximum(norm, eachrow(nodal_displacements(bolt))) >= 0.99 * size_m
        # 머리와 너트가 관을 미는 힘은 서로 지워진다.
        @test norm(history.steps[1].contacts[1].force_n) < 1e-3 * FORCE_N
    end

    @testset "나눈 격자와 고정한 볼트" begin
        # 바닥에 고정한 볼트의 머리가 블록을 누른다. 볼트의 고정 면 가까이의 요소를 나눈다.
        axis = [0.0, 0.0, 1.0]
        bolt = ShapeUnion([disc(axis, 5, 0, 26), disc(axis, 9, 20, 26)])
        mesh = solid_mesh(bolt, 0.004; origin=(-0.01, -0.01, 0.0))
        fine = refine_elements(mesh, [element for (element, nodes) in ((element, element_nodes(mesh, element)) for element in mesh.active_elements)
                                      if all(node -> node_coordinates(mesh)[node, 3] < 0.005, nodes)])
        @test !isempty(fine.hanging_nodes)
        tube_mesh = solid_mesh(ShapeDifference(disc(axis, 12, 0, 20), disc(axis, 6, -5, 25)), 0.004)
        fixed(mesh) = [FixedSupport(face_quadrature(mesh, FaceSelector(3, 0.0)), [1, 2, 3], (0.0, 0.0, 0.0))]
        shortenings = map((mesh, fine)) do bolt_mesh
            parts = [SolidPart("bolt", SolidProblem(bolt_mesh, STEEL; supports=fixed(bolt_mesh))), SolidPart("tube", SolidProblem(tube_mesh, STEEL; supports=fixed(tube_mesh)))]
            pairs = [find_contact(parts, 1, 2; search_distance_m=1e-4)]
            history = solve_contact_history(parts, pairs; bolts=[bolt_section(parts, pairs, 1; force_n=FORCE_N)])
            pressed_n = abs(history.steps[1].contacts[1].force_n[3])
            @test pressed_n ≈ FORCE_N rtol = 1e-4
            # 고정 면을 지나는 자리는 자를 수 없다.
            @test_throws ArgumentError bolt_section(parts, pairs, 1; force_n=FORCE_N, section_point=(0.0, 0.0, 0.001))
            @test_throws ArgumentError bolt_section(parts, pairs, 1; force_n=FORCE_N, section_point=(0.0, 0.0, 0.03))
            only(history.shortenings_m)
        end
        @test shortenings[2] ≈ shortenings[1] rtol = 0.02
    end

    @testset "하중을 되돌리면 마찰이 남는다" begin
        # 바닥에 눌린 블록을 옆으로 민다. 누르는 힘도 하중이므로 함께 줄어든다.
        lower = Box((0.0, 0.0, 0.025), (0.05, 0.05, 0.05))
        upper = Box((0.0, 0.0, 0.075), (0.05, 0.05, 0.05))
        lower_mesh, upper_mesh = solid_mesh(lower, 0.025), solid_mesh(upper, 0.025)
        top = face_quadrature(upper_mesh, bounding_face(upper, "z_max"))
        parts = [SolidPart("lower", SolidProblem(lower_mesh, STEEL; supports=[FixedSupport(face_quadrature(lower_mesh, bounding_face(lower, "z_min")), [1, 2, 3], (0.0, 0.0, 0.0))])),
                 SolidPart("upper", SolidProblem(upper_mesh, STEEL; supports=[FixedSupport(top, [1], (4e-4, 0.0, 0.0))], loads=[surface_load_from_force(top, (0.0, 0.0, -1e5))]))]
        pairs = [find_contact(parts, 1, 2; kind=:friction, friction_coefficient=0.2, search_distance_m=1e-3)]
        history = solve_contact_history(parts, pairs; load_factors=[1.0, 0.5])
        shear_n = [abs(step.contacts[1].force_n[1]) for step in history.steps]
        @test shear_n[1] ≈ 0.2 * 1e5 rtol = 1e-3
        # 한 번에 0.5를 주면 앞으로 미끄러지지만, 되돌리면 (변위 2e-4 m) 뒤로 미끄러져 마찰의 방향이 바뀐다.
        directions = [sign(step.contacts[1].force_n[1]) for step in history.steps]
        @test directions[1] == -directions[2]
        @test shear_n[2] ≈ 0.2 * 0.5e5 rtol = 1e-3
        direct = solve_contact_history(parts, pairs; load_factors=[0.5])
        @test sign(direct.steps[1].contacts[1].force_n[1]) == directions[1]
        @test isempty(history.bolts) && isempty(history.shortenings_m)
    end

    @testset "잘못된 입력" begin
        parts, pairs = free_joint([0.0, 0.0, 1.0], 0.006; head_kind=:frictionless)
        @test_throws ArgumentError bolt_section(parts, pairs, 1; force_n=-1.0)
        @test_throws ArgumentError bolt_section(parts, pairs, 1; force_n=1.0, axis=(0.0, 0.0, 0.0))
        @test_throws ArgumentError bolt_section(parts, ContactPair[], 1; force_n=1.0)
        @test_throws ArgumentError bolt_section(parts, ContactPair[], 1; force_n=1.0, axis=(0.0, 0.0, 1.0))
        @test_throws ArgumentError solve_contact_history(parts, pairs; load_factors=Float64[])
        @test_throws ArgumentError solve_contact_history(parts, pairs; load_factors=[NaN])
    end
end

shape_entry(type; keys...) = merge(Dict{String, Any}("type" => type), Dict{String, Any}(string(key) => value for (key, value) in keys))
upright(radius, low, high; keys...) =
    shape_entry("cylinder"; center=[0.0, 0.0, (low + high) / 2], axis=[0.0, 0.0, 1.0], radius=radius, length=high - low, keys...)
case_part(name, size_m, shapes...) = Dict{String, Any}("name" => name, "geometry" => Dict{String, Any}("shapes" => collect(Any, shapes)),
                                                       "mesh" => Dict{String, Any}("element_size" => size_m))
plate(name, middle_m) = case_part(name, 0.01, shape_entry("box"; center=[0.0, 0.0, middle_m], size=[0.04, 0.04, 0.01]),
                                  upright(0.006, -0.1, 0.1; operation="difference"))
friction(first, second) = Dict{String, Any}("parts" => [first, second], "type" => "friction", "friction_coefficient" => 0.2)

# 볼트 하나로 조인 판 두 장. 위 판을 옆으로 민다.
function plates_case(solver="solid3d_contact"; changes...)
    params = Dict{String, Any}(
        "material" => Dict{String, Any}("youngs_modulus" => 200e9, "poisson_ratio" => 0.3, "density" => 7800.0),
        "part" => Any[plate("lower", 0.005), plate("upper", 0.015),
                      case_part("bolt", 0.006, upright(0.005, -0.006, 0.026), upright(0.009, -0.006, 0.0), upright(0.009, 0.02, 0.026))],
        "fixed" => Any[Dict{String, Any}("part" => "lower", "face" => "x_min")],
        "load" => Any[Dict{String, Any}("part" => "upper", "face" => "x_max", "force" => [2000.0, 0.0, 0.0])],
        "contact" => Any[friction("lower", "upper"), friction("lower", "bolt"), friction("upper", "bolt")],
        "bolt" => Any[Dict{String, Any}("part" => "bolt", "force" => FORCE_N)],
        "section" => Any[Dict{String, Any}("name" => "shank $(height_m)", "part" => "bolt", "position" => [0.0, 0.0, height_m], "normal" => [0.0, 0.0, 1.0])
                         for height_m in (0.002, 0.01, 0.0193)],
        "analysis" => Dict{String, Any}("load_factors" => [1.0, 0.0]))
    return NuriCore.Case("plates", solver, merge(params, Dict{String, Any}(string(key) => value for (key, value) in changes)))
end

reasons(result, name) = [decision.reason for decision in result.decisions.decisions if startswith(decision.name, name)]

@testset "볼트 케이스 파일" begin
    result = run_solid3d_contact_case(plates_case())
    @test result.history.load_factors == [0.0, 1.0, 0.0]
    @test result.solution === last(result.history.steps)
    @test only(result.history.bolt_forces_n[1]) ≈ FORCE_N rtol = 1e-6
    # 마찰의 한도 4 kN보다 작은 2 kN은 판 사이와 볼트 머리의 마찰이 버틴다.
    @test isempty(reasons(result, "result.loose_part"))
    @test only(result.history.bolt_forces_n[2]) ≈ FORCE_N rtol = 0.05
    @test !isempty(reasons(result, "bolt.bolt.axis")) && !isempty(reasons(result, "bolt.bolt.section"))
    @test isempty(reasons(result, "bolt.joint"))
    # 볼트의 단면마다 걸리는 힘이 볼트의 축력과 같다. 조임을 넣는 자리와 머리에 닿은 요소를 잘라도 같다.
    for section in result.sections
        @test section.normal_force_n ≈ only(last(result.history.bolt_forces_n)) rtol = 1e-3
        @test section.area_m2 ≈ pi * 0.005^2 rtol = 1e-3
    end
    text = solid3d_contact_summary(result)
    @test occursin("Bolt bolt: axis (0.0, 0.0, 1.0)", text) && occursin("shortening", text)

    # 조이지 않으면 떨어질 수 있는 부품이 이어지지 않는다. 조이면 판이 함께 흔들린다.
    modal = run_solid3d_modal_case(plates_case("solid3d_modal"; analysis=Dict{String, Any}("mode_count" => 1)))
    @test modal.modal.rigid_mode_count == 0
    @test !isempty(reasons(modal, "bolt.bolt.loaded_force"))
    # 하중에 곱하는 값도 쓴다: 0이면 조이기만 한 상태라 축력이 조인 힘 그대로다.
    loaded_force(result) = only(decision.value for decision in result.decisions.decisions if decision.name == "bolt.bolt.loaded_force")
    unloaded = run_solid3d_modal_case(plates_case("solid3d_modal"; analysis=Dict{String, Any}("mode_count" => 1, "load_factors" => [0.0])))
    @test loaded_force(unloaded) ≈ FORCE_N rtol = 1e-6
    @test abs(loaded_force(modal) / FORCE_N - 1) > 1e-5

    glued = run_solid3d_contact_case(plates_case(; contact=Any[]))
    @test any(contains("모든 부품이 붙어"), reasons(glued, "bolt.joint"))

    entry = Dict{String, Any}("part" => "bolt", "force" => FORCE_N)
    for bolts in (Any[Dict{String, Any}("part" => "bolt")], Any[Dict{String, Any}("force" => 1.0)], Any[entry, entry],
                  Any[merge(entry, Dict("part" => "screw"))], Any[merge(entry, Dict("force" => -1.0))])
        @test_throws ArgumentError run_solid3d_contact_case(plates_case(; bolt=bolts))
    end

    # 조인 판을 흔든다: 공진은 고유 진동수에 있다. 조이는 힘이 작으면 미끄러진다고 알린다.
    shaking = Dict{String, Any}("frequency_range" => [10.0, 1.2 * modal.modal.frequencies_hz[1]])
    side_load(force_n) = Any[Dict{String, Any}("part" => "upper", "face" => "x_max", "force" => [0.0, 0.0, force_n])]
    shaken = run_solid3d_harmonic_case(plates_case("solid3d_harmonic"; analysis=shaking, load=side_load(1.0)))
    @test isempty(reasons(shaken, "result.overloaded_contact"))
    @test !isempty(reasons(shaken, "bolt.bolt.loaded_force"))
    # 부품마다의 최대 응력에 볼트를 조인 응력이 들어간다. 합친 최대 응력은 요소에서 찾은 최대와 같은 요소에서 읽는다.
    @test Set(part.name for part in shaken.parts) == Set(["lower", "upper", "bolt"]) && shaken.has_steady_load
    for part in shaken.parts
        highest = part.check.combined.highest
        total_pa = NuriSolid3D.vibration_peak(part.response, NuriSolid3D.used_exclusion(part.check.exclusion), NuriSolid3D.total_of)[1]
        @test highest.stress.total_pa ≈ total_pa rtol = 0.02
        @test highest.stress.total_pa > 5 * part.check.stress_pa # 조인 응력이 훨씬 크다.
    end
    @test !isempty(reasons(shaken, "result.load_stiffening"))
    loosened = run_solid3d_harmonic_case(plates_case("solid3d_harmonic"; analysis=shaking, load=side_load(2000.0)))
    @test loosened.peak_frequency_hz ≈ shaken.peak_frequency_hz
    @test !isempty(reasons(loosened, "result.overloaded_contact"))
end

end
