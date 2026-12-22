# 크기가 다른 요소가 섞인 격자와 최대 응력 기준 자동 나누기 (작업 113)
using NuriCore, NuriGeometry, NuriSolid3D, Test

plane(mesh, axis, value) = face_quadrature(mesh, FaceSelector(axis, value))

# 점 근처의 쓰이는 요소를 나눈다.
function refine_near(mesh, point, radius_m)
    chosen = filter(mesh.active_elements) do element
        center = reference_to_physical(mesh, element, (0.0, 0.0, 0.0))
        return sqrt(sum(abs2, center .- point)) < radius_m
    end
    return refine_elements(mesh, chosen)
end

@testset "응력 기준 요소 나누기" begin
    @testset "걸린 절점: 고른 인장 상자는 정확하다" begin
        box = Box((0.1, 0.025, 0.025), (0.2, 0.05, 0.05))
        mesh = refine_near(refine_near(solid_mesh(box, 0.025), (0.1, 0.0, 0.0), 0.05), (0.1, 0.0, 0.0), 0.03)
        @test mesh.max_level == 2
        @test !isempty(mesh.hanging_nodes)
        # 가중치의 합은 1이고, 가중치로 섞은 자리는 걸린 절점의 자리다. 섞는 절점은 걸려 있지 않다.
        coordinates = node_coordinates(mesh)
        for (node, weights) in mesh.hanging_nodes
            @test all(entry -> !haskey(mesh.hanging_nodes, entry[1]), weights)
            @test sum(last, weights) ≈ 1 atol = 1e-12
            @test sum(weight .* coordinates[master, :] for (master, weight) in weights) ≈ coordinates[node, :] atol = 1e-12
        end
        supports = [FixedSupport(plane(mesh, axis, 0.0), [axis], (0.0, 0.0, 0.0)) for axis in 1:3]
        problem = SolidProblem(mesh, LinearElastic(200e9, 0.3); supports=supports,
                               loads=[surface_load_from_force(plane(mesh, 1, 0.2), (2500.0, 0.0, 0.0))])
        solution, _ = solve_linear(problem)
        @test max_von_mises(solution) ≈ 1e6 rtol = 1e-6
        # 벌칙 고정의 변위 오차는 상대 1e-4 수준이라 변위 차이로 비교한다.
        stretch = displacement_at(solution, (0.2, 0.05, 0.05)) .- displacement_at(solution, (0.0, 0.0, 0.0))
        @test stretch[1] ≈ 1e6 / 200e9 * 0.2 rtol = 1e-6
        @test stretch[2] ≈ -0.3 * 1e6 / 200e9 * 0.05 rtol = 1e-6
    end

    @testset "잘린 막대의 고른 인장" begin
        radius_m = 0.05
        rod = Cylinder((0.1, 0.0, 0.0), (1.0, 0.0, 0.0), radius_m, 0.2)
        mesh = refine_near(solid_mesh(rod, 0.0271), (0.1, radius_m, 0.0), 0.03)
        problem = SolidProblem(mesh, LinearElastic(200e9, 0.0);
                               supports=[FixedSupport(plane(mesh, 1, 0.0), [1, 2, 3], (0.0, 0.0, 0.0))],
                               loads=[surface_load_from_force(plane(mesh, 1, 0.2), (1e6 * pi * radius_m^2, 0.0, 0.0))])
        @test max_von_mises(solve_linear(problem)[1]) ≈ 1e6 rtol = 0.05
    end

    @testset "큰 변형과 좌굴은 균일 격자와 같다" begin
        beam = Box((0.5, 0.025, 0.025), (1.0, 0.05, 0.05))
        function beam_solution(mesh, force_n, solve)
            return solve(SolidProblem(mesh, LinearElastic(1e9, 0.0);
                                      supports=[FixedSupport(plane(mesh, 1, 0.0), [1, 2, 3], (0.0, 0.0, 0.0))],
                                      loads=[surface_load_from_force(plane(mesh, 1, 1.0), force_n)]))
        end
        uniform = solid_mesh(beam, 0.05)
        mixed = refine_near(uniform, (0.5, 0.025, 0.05), 0.11)
        @test !isempty(mixed.hanging_nodes)
        tip(solution) = displacement_at(solution, (1.0, 0.025, 0.025))
        bending = [beam_solution(mesh, (0.0, 0.0, -1000.0), solve_large_deformation) for mesh in (uniform, mixed)]
        @test collect(tip(bending[2])) ≈ collect(tip(bending[1])) rtol = 5e-3
        factors = [linear_buckling(beam_solution(mesh, (-100.0, 0.0, 0.0), problem -> solve_linear(problem)[1])).load_factors[1]
                   for mesh in (uniform, mixed)]
        @test factors[2] ≈ factors[1] rtol = 5e-3
    end

    @testset "면 번호로 고른 표면은 크기가 섞여도 넓이가 같다" begin
        tube = read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "quarter_tube.step"))
        catalog = boundary_faces(tube)
        mesh = refine_near(solid_mesh(tube, 0.005), (0.02, 0.0, 0.0), 0.012)
        for face in catalog.faces
            quadrature = face_quadrature(mesh, CadFaceSelector(catalog, [face.number]))
            @test face_area(quadrature) ≈ face.area_m2 rtol = 1e-10
        end
    end

    @testset "멈춤 규칙" begin
        status = NuriSolid3D.stress_refinement_status
        @test status([0.01], 0.03) == :continue
        @test status([-0.015, -0.022], 0.03) == :converged
        @test status([-0.03, -0.075, -0.034], 0.03) == :continue
        @test status([-0.03, -0.075, -0.034, -0.005], 0.03) == :converged
        @test status([0.27, 0.39, 0.37], 0.03) == :growing
        # 커지는 정도가 빨리 줄면 무한대 응력이 아니라 아직 거친 격자다.
        @test status([0.5, 0.3, 0.12], 0.03) == :continue
    end

    @testset "직각 오목 모서리는 믿을 수 없다고 알린다" begin
        bracket = ShapeUnion(Box((0.05, 0.01, 0.01), (0.1, 0.02, 0.02)), Box((0.01, 0.01, 0.05), (0.02, 0.02, 0.1)))
        problem_for(mesh) = SolidProblem(mesh, LinearElastic(200e9, 0.3);
            supports=[FixedSupport(plane(mesh, 3, 0.1), [1, 2, 3], (0.0, 0.0, 0.0))],
            loads=[surface_load_from_force(plane(mesh, 1, 0.1), (0.0, 0.0, -100.0))])
        _, refinement = solve_stress_refined(problem_for, solid_mesh(bracket, 0.01))
        @test refinement.status == :growing
        @test startswith(refinement.reason, "경고")
        # 모서리는 x = 0.02, z = 0.02에 있다.
        @test all(isapprox.(refinement.steps[end].point[[1, 3]], 0.02; atol=1e-9))
        # 이론: 요소를 반으로 줄일 때마다 2^0.4555 = 1.37배
        @test refinement.steps[end].stress_pa / refinement.steps[end - 1].stress_pa ≈ 2^0.4555 rtol = 0.03
        _, limited = solve_stress_refined(problem_for, solid_mesh(bracket, 0.01); max_refinements=1)
        @test limited.status == :limit
        @test length(limited.steps) == 2
        @test_throws ArgumentError solve_stress_refined(problem_for, solid_mesh(bracket, 0.01); tolerance=0.0)
    end

    @testset "케이스 파일: 구멍 뚫린 판 (CalculiX)" begin
        root = joinpath(@__DIR__, "..", "..", "..")
        case = NuriCore.load_case(joinpath(root, "examples", "solid3d", "plate_hole_pull.toml"))
        case.params["geometry"]["step"] = joinpath(root, case.params["geometry"]["step"])
        result = NuriCore.run_case(case)
        mesh = result.solution.problem.mesh
        stress_pa, point = largest_von_mises(result.solution)
        @test stress_pa ≈ 3.1995e8 rtol = 0.03
        @test hypot(point[1] + 0.02, point[2] - 0.005) ≈ 0.008 rtol = 1e-3
        @test displacement_at(result.solution, (0.05, 0.03, 0.005))[1] ≈ 5.53255e-5 rtol = 1e-3
        # 균일 2 mm 격자 (약 20만 자유도)의 1/3보다 적다.
        @test 3 * mesh.node_count < 65_000
        decisions = Dict(decision.name => decision for decision in result.decisions.decisions)
        @test decisions["mesh.stress_refinement"].value
        @test decisions["mesh.stress_refinements"].value >= 2
        @test !startswith(decisions["mesh.stress_refinements"].reason, "경고")
        @test occursin("–", solid3d_summary(result))
        # 요소 크기를 정하면 자동으로 나누지 않는다.
        log = NuriCore.DecisionLog()
        @test !NuriSolid3D.wants_stress_refinement!(log, Dict{String, Any}("element_size" => 0.005))
        @test NuriSolid3D.wants_stress_refinement!(log, Dict{String, Any}("element_size" => 0.005, "stress_refinement" => true))
        @test_throws ArgumentError NuriSolid3D.wants_stress_refinement!(log, Dict{String, Any}("stress_refinement" => "yes"))
    end
end
