# 크게 움직이는 접촉 시험: 기울기의 유한 차분, 요소 여럿을 지나가는 미끄러짐, 붙인 보의 큰 휨, 원기둥에 닿는 보, 케이스 파일의 자동 판단.
module MovingContactTest

using Test
using NuriCore
using NuriGeometry
using NuriSolid3D
using LinearAlgebra
using Random

const E = 200e9

function part(name, shape, h; supports=mesh -> FixedSupport[], loads=mesh -> SurfaceLoad[], origin=bounding_box(shape).lo)
    mesh = solid_mesh(shape, h; origin=origin)
    return SolidPart(name, SolidProblem(mesh, LinearElastic(E, 0.3); supports=supports(mesh), loads=loads(mesh), allow_free=true))
end

clamp_face(shape, face, move=(0.0, 0.0, 0.0)) = mesh -> [FixedSupport(face_quadrature(mesh, bounding_face(shape, face)), [1, 2, 3], move)]
push_face(shape, face, force_n) = mesh -> [surface_load_from_force(face_quadrature(mesh, bounding_face(shape, face)), force_n)]

# 절점마다 f(X)인 변위.
function displacement_of(f, problem)
    coordinates = node_coordinates(problem.mesh)
    return reduce(vcat, [collect(f((coordinates[k, 1], coordinates[k, 2], coordinates[k, 3]))) for k in axes(coordinates, 1)])
end

const BEAM = Box((0.1, 0.01, 0.005), (0.2, 0.02, 0.01))
const CYLINDER = Cylinder((0.15, 0.01, -0.03), (0.0, 1.0, 0.0), 0.02, 0.04)

beam_parts(h, load_n) = [part("beam", BEAM, h; supports=clamp_face(BEAM, "x_min"), loads=push_face(BEAM, "x_max", (0.0, 0.0, -load_n))),
                         part("cylinder", CYLINDER, h; supports=mesh -> [clamp_face(CYLINDER, "y_min")(mesh); clamp_face(CYLINDER, "y_max")(mesh)])]

@testset "크게 움직이는 접촉" begin
    # 휜 두 부품에서 틈 g의 기울기 r = ∂g/∂u를 유한 차분과 견준다. 접촉점이 옮겨 가는 효과는 g에 1차로 나타나지 않는다.
    @testset "틈의 기울기" begin
        parts = beam_parts(0.01, 0.0)
        surfaces = NuriSolid3D.SurfacePoints.(parts)
        numberings = NuriSolid3D.part_numberings(parts)
        bent = displacement_of(x -> (-0.4 * x[1] * x[3], 0.0, -0.0105 * (x[1] / 0.15)^2), parts[1].problem)
        swollen = displacement_of(x -> (0.0, 0.0, 0.05 * (x[1] - 0.15)), parts[2].problem)
        find(u_a, u_b) = NuriSolid3D.find_moving_contacts(surfaces..., u_a, u_b; reach_m=0.0)
        points = find(bent, swollen)
        @test length(points) > 20
        random = MersenneTwister(1)
        change_a, change_b = 1e-7 .* randn(random, length(bent)), 1e-7 .* randn(random, length(swollen))
        gaps(sign) = Dict(point.point_a => point.gap_m for point in find(bent .+ sign .* change_a, swollen .+ sign .* change_b))
        forward, backward = gaps(1.0), gaps(-1.0)
        a_values(point) = NuriSolid3D.weighted_sum(surfaces[1].values[point.point_a],
                                                   NuriSolid3D.element_displacements(surfaces[1], change_a, surfaces[1].positions[point.point_a]))
        b_values(point) = NuriSolid3D.weighted_sum(point.values_b, NuriSolid3D.element_displacements(surfaces[2], change_b, point.position_b))
        predicted = [dot(point.normal, a_values(point) .- b_values(point)) for point in points if haskey(forward, point.point_a) && haskey(backward, point.point_a)]
        measured = [(forward[point.point_a] - backward[point.point_a]) / 2 for point in points if haskey(forward, point.point_a) && haskey(backward, point.point_a)]
        @test length(measured) > 20
        @test maximum(abs, predicted .- measured) < 0.01 * maximum(abs, measured)

        # 잘린 요소를 묶는 스프링은 강체 회전과 2차식 변위에 힘을 내지 않는다.
        cylinder = parts[2].problem
        ties, _ = NuriSolid3D.cut_ties(cylinder, NuriSolid3D.part_numberings(parts[2:2])[1])
        turned = displacement_of(x -> (cos(1.0) * x[1] - sin(1.0) * x[3] - x[1], 0.0, sin(1.0) * x[1] + cos(1.0) * x[3] - x[3]), cylinder)
        curved = displacement_of(x -> (x[1]^2, x[2] * x[3], x[3]^2 - x[1] * x[2]), cylinder)
        rough = displacement_of(x -> (sin(500 * x[1]), 0.0, 0.0), cylinder)
        @test norm(ties * rough) > 0
        @test norm(ties * turned) < 1e-9 * opnorm(ties, 1) * norm(turned)
        @test norm(ties * curved) < 1e-9 * opnorm(ties, 1) * norm(curved)
        @test issymmetric(round.(ties ./ opnorm(ties, 1); digits=12))
    end

    # 판에 겹쳐 놓은 블록을 요소 네 개만큼 옮긴다. 판의 가운데에 대칭인 두 자리에서 누르는 힘이 같고, 옆으로 미는 힘은 없다.
    @testset "요소 여럿을 지나는 미끄러짐" begin
        plate = Box((0.05, 0.02, 0.005), (0.1, 0.04, 0.01))
        overlap_m = 1e-5
        block = Box((0.03, 0.02, 0.015 - overlap_m), (0.02, 0.02, 0.01))
        slide_m = 0.04
        parts = [part("plate", plate, 0.01; supports=clamp_face(plate, "z_min")),
                 part("block", block, 0.01; supports=clamp_face(block, "z_max", (slide_m, 0.0, 0.0)))]
        history = solve_moving_contact(parts, [moving_contact(parts, 1, 2)]; load_factors=[0.0, 0.5, 1.0])
        start, middle, finish = [step.contacts[1] for step in history.steps]
        @test start.max_pressure_pa > 1e7
        @test abs(finish.force_n[3]) ≈ abs(start.force_n[3]) rtol = 1e-3
        @test abs(middle.force_n[3]) ≈ abs(start.force_n[3]) rtol = 1e-3
        @test all(summary -> abs(summary.force_n[1]) < 1e-6 * abs(summary.force_n[3]), (start, middle, finish))
        @test displacement_at(history.steps[3].solutions[2], (0.03, 0.02, 0.02 - overlap_m))[1] ≈ slide_m rtol = 1e-6
    end

    @testset "붙인 보의 큰 휨은 한 덩어리와 같다" begin
        load_n = 6000.0
        root, tip = Box((0.05, 0.01, 0.005), (0.1, 0.02, 0.01)), Box((0.15, 0.01, 0.005), (0.1, 0.02, 0.01))
        whole = part("whole", BEAM, 0.01; supports=clamp_face(BEAM, "x_min"), loads=push_face(BEAM, "x_max", (0.0, 0.0, -load_n)))
        parts = [part("root", root, 0.01; supports=clamp_face(root, "x_min")), part("tip", tip, 0.01; loads=push_face(tip, "x_max", (0.0, 0.0, -load_n)))]
        glued = solve_moving_contact(parts, MovingContact[]; bonded=[find_contact(parts, 1, 2; kind=:bonded, search_distance_m=1e-4)])
        expected = displacement_at(solve_large_deformation(whole.problem), (0.2, 0.01, 0.005))
        found = displacement_at(glued.steps[1].solutions[2], (0.2, 0.01, 0.005))
        # 끝이 길이의 1/5보다 많이 처진다.
        @test expected[3] < -0.04
        @test all(isapprox.(found, expected; atol=2e-3 * norm(expected)))
    end

    # 처음에는 10 mm 떨어진 원기둥에 보가 휘어서 닿는다. 작은 요소에서 처짐이 한 값으로 모인다.
    @testset "원기둥에 닿는 보" begin
        load_n = 3000.0
        histories = [(parts = beam_parts(h, load_n); solve_moving_contact(parts, [moving_contact(parts, 1, 2)])) for h in (0.01, 0.0067, 0.005)]
        solutions = [history.steps[1] for history in histories]
        tips = [displacement_at(solution.solutions[1], (0.2, 0.01, 0.005))[3] for solution in solutions]
        @test maximum(tips) - minimum(tips) < 0.02 * abs(tips[end])
        contact = solutions[end].contacts[1]
        # 보가 원기둥을 아래로 누른다. 틈을 먼저 닫아야 하므로 하중의 일부만 원기둥이 받는다.
        push_n = contact.pair.part_a == 1 ? contact.force_n : .-contact.force_n
        @test -load_n < push_n[3] < -0.4 * load_n
        coarse = solutions[1].contacts[1]
        @test norm(coarse.force_n) ≈ norm(contact.force_n) rtol = 0.02
        @test maximum(solutions[end].spring_force_ratio) < 1e-3
        @test contact.max_penetration_m < 1e-5
        # 하중이 없으면 닿지 않는다.
        parts = beam_parts(0.01, 0.0)
        free = solve_moving_contact(parts, [moving_contact(parts, 1, 2)]).steps[1]
        @test free.contacts[1].area_m2 == 0 && free.contacts[1].force_n == (0.0, 0.0, 0.0)
    end

    @testset "틀린 입력" begin
        parts = beam_parts(0.01, 1.0)
        contacts = [moving_contact(parts, 1, 2)]
        @test_throws ArgumentError moving_contact(parts, 1, 1)
        @test_throws ArgumentError moving_contact(parts, 1, 2; penalty_factor=0)
        @test_throws ArgumentError solve_moving_contact(parts, contacts; load_factors=Float64[])
        @test_throws ArgumentError solve_moving_contact(parts, contacts; bonded=[find_contact(parts, 1, 2; search_distance_m=0.02)])
        @test_throws ErrorException solve_moving_contact(beam_parts(0.01, 3000.0), contacts; max_iterations=1, max_cuts=1)
    end
end

shape_table(; keys...) = Dict{String, Any}(string(key) => value for (key, value) in keys)

function beam_case(; load_n=3000.0, contact_type="frictionless", analysis=Dict{String, Any}(), contact=Dict{String, Any}())
    parts = Any[shape_table(name="beam", geometry=shape_table(shapes=Any[shape_table(type="box", center=[0.1, 0.01, 0.005], size=[0.2, 0.02, 0.01])])),
                shape_table(name="cylinder", geometry=shape_table(shapes=Any[shape_table(type="cylinder", center=[0.15, 0.01, -0.03], axis=[0.0, 1.0, 0.0],
                                                                                        radius=0.02, length=0.04)]))]
    return NuriCore.Case("beam", "solid3d_contact", shape_table(
        material=shape_table(youngs_modulus=E, poisson_ratio=0.3), mesh=shape_table(element_size=0.01), part=parts,
        fixed=Any[shape_table(part="beam", face="x_min"), shape_table(part="cylinder", face="y_min"), shape_table(part="cylinder", face="y_max")],
        load=Any[shape_table(part="beam", face="x_max", force=[0.0, 0.0, -load_n])],
        contact=Any[merge(shape_table(parts=["beam", "cylinder"], type=contact_type), contact)], analysis=analysis))
end

@testset "크게 움직이는 접촉의 케이스 파일" begin
    decision(result, name) = only(entry for entry in result.decisions.decisions if entry.name == name)
    has(result, name) = any(entry -> entry.name == name, result.decisions.decisions)
    large(value) = shape_table(geometric_nonlinearity=value)
    # 자동: 많이 휘면 큰 변형으로 바꾼다. 접촉을 찾는 거리는 작은 변형에만 쓴다.
    wide = shape_table(search_distance=0.02)
    automatic = run_solid3d_contact_case(beam_case(; load_n=8000.0, contact=wide))
    @test decision(automatic, "analysis.geometric_nonlinearity").value == "on"
    @test automatic.solution.solutions[1].nonlinear
    @test !has(automatic, "result.large_rotation")
    # 켜면 떨어져 있는 부품도 찾는 거리 없이 이어진다.
    chosen = run_solid3d_contact_case(beam_case(; load_n=8000.0, analysis=large("on")))
    @test decision(chosen, "analysis.geometric_nonlinearity").mode == :user
    @test max_displacement(chosen.solution.solutions[1])[1] ≈ max_displacement(automatic.solution.solutions[1])[1] rtol = 1e-6
    @test occursin("frictionless", solid3d_contact_summary(chosen))
    # 끄면 작은 변형으로 풀고 알린다.
    small = run_solid3d_contact_case(beam_case(; load_n=8000.0, contact=wide, analysis=large("off")))
    @test has(small, "result.large_rotation") && !small.solution.solutions[1].nonlinear
    # 조금만 휘면 작은 변형 그대로다.
    gentle = run_solid3d_contact_case(beam_case(; load_n=100.0, contact=wide))
    @test decision(gentle, "analysis.geometric_nonlinearity").value == "off"
    @test_throws ArgumentError run_solid3d_contact_case(beam_case(; analysis=large("maybe")))
    rough = merge(wide, shape_table(friction_coefficient=0.2))
    @test_throws ArgumentError run_solid3d_contact_case(beam_case(; contact_type="friction", contact=rough, analysis=large("on")))
end

end
