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
        # 따로 수렴해야 하는 응력이 여럿이면 가장 많이 바뀐 것을 본다. 큰 값이 그대로여도 작은 값의 변화를 놓치지 않는다.
        step(separate_pa) = NuriSolid3D.StressRefinementStep(1, 1, 100.0, (0.0, 0.0, 0.0), separate_pa)
        @test NuriSolid3D.stress_changes([step([100.0, 50.0]), step([101.0, 40.0])]) ≈ [-0.2]
        @test status([0.01], 0.03) == :continue
        @test status([-0.015, -0.022], 0.03) == :converged
        @test status([-0.03, -0.075, -0.034], 0.03) == :continue
        @test status([-0.03, -0.075, -0.034, -0.005], 0.03) == :converged
        @test status([0.27, 0.39, 0.37], 0.03) == :growing
        # 커지는 정도가 빨리 줄면 무한대 응력이 아니라 아직 거친 격자다.
        @test status([0.5, 0.3, 0.12], 0.03) == :continue
    end

    @testset "둥글기가 없는 오목한 모서리 찾기" begin
        near(shape, point; distance_m=1e-3) = NuriSolid3D.near_sharp_corner(StressExclusion(shape, 0.004), point, distance_m)
        bracket = ShapeUnion(Box((0.05, 0.01, 0.01), (0.1, 0.02, 0.02)), Box((0.01, 0.01, 0.05), (0.02, 0.02, 0.1)))
        @test near(bracket, (0.02, 0.013, 0.02))
        @test near(bracket, (0.0207, 0.005, 0.0207))
        @test !near(bracket, (0.0215, 0.01, 0.02))
        # 볼록한 모서리와 평평한 면은 아니다.
        @test !near(bracket, (0.0, 0.0, 0.0))
        @test !near(bracket, (0.1, 0.01, 0.02))
        @test !near(bracket, (0.05, 0.01, 0.02))
        # 둥근 구멍의 벽과 가장자리는 아니다. 반지름이 뺄 거리의 1/4이어도 같다.
        for radius_m in (0.008, 0.001)
            plate = ShapeDifference(Box((0.0, 0.0, 0.0), (0.06, 0.04, 0.01)), Cylinder((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), radius_m, 0.02))
            @test !near(plate, (radius_m, 0.0, 0.0))
            @test !near(plate, (0.0, radius_m, 0.005))
        end
        # 막힌 구멍의 바닥 모서리는 오목하고 날카롭다.
        blind = ShapeDifference(Box((0.0, 0.0, 0.0), (0.06, 0.04, 0.02)), Cylinder((0.0, 0.0, 0.01), (0.0, 0.0, 1.0), 0.008, 0.02))
        @test near(blind, (0.008 * cos(0.7), 0.008 * sin(0.7), 0.0))
        @test !near(blind, (0.008 * cos(0.7), 0.008 * sin(0.7), 0.01))
        # STEP은 삼각형의 변으로 찾는다. 구멍 벽의 다각형 꼭짓점은 모서리가 아니다.
        stepped = read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "stepped_plate.step"))
        edges = NuriSolid3D.concave_edges(stepped)
        @test length(edges) == 2
        @test all(edge -> edge[1][1] ≈ 0 && edge[2][1] ≈ 0 && abs(edge[1][2]) ≈ 0.015 && abs(edge[2][2]) ≈ 0.015, edges)
        @test near(stepped, (0.0005, 0.015, 0.0))
        @test !near(stepped, (-0.022, 0.005, 0.0))
        @test isempty(NuriSolid3D.concave_edges(read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "plate_hole.step"))))
        @test_throws ArgumentError StressExclusion(bracket, 0.0)
    end

    @testset "고정 면 가장자리를 빼면 굽힘 이론과 같다" begin
        beam = Box((0.1, 0.01, 0.01), (0.2, 0.02, 0.02))
        problem_for(mesh) = SolidProblem(mesh, LinearElastic(200e9, 0.3);
            supports=[FixedSupport(plane(mesh, 1, 0.0), [1, 2, 3], (0.0, 0.0, 0.0))],
            loads=[surface_load_from_force(plane(mesh, 1, 0.2), (0.0, 0.0, -100.0))])
        solution, refinement = solve_stress_refined(problem_for, solid_mesh(beam, 0.01))
        exclusion = refinement.exclusion
        @test exclusion.distance_m ≈ 0.01
        @test [spot.description for spot in exclusion.spots] == ["고정 면 (fixed 1)"]
        @test exclusion.spots[1].point[1] < 0.005
        @test refinement.status == :converged
        # σ = 6 P (L − x) / (b h²), 잰 자리 x
        final = refinement.steps[end]
        @test final.point[1] > 0.01
        @test final.stress_pa ≈ 6 * 100 * (0.2 - final.point[1]) / 0.02^3 rtol = 0.02
        @test exclusion.spots[1].stress_pa > 1.5 * final.stress_pa
        @test NuriSolid3D.depends_on_distance(exclusion, final.point)
        # 형상의 끝 모서리에 있고 요소 경계에 놓인 점의 변위도 읽는다.
        @test displacement_at(solution, (0.2, 0.02, 0.02))[3] < 0
        @test largest_von_mises(solution, exclusion)[1] ≈ final.stress_pa
        @test startswith(NuriSolid3D.excluded_stress_reason(exclusion, exclusion.spots[1]), "경고")
    end

    @testset "대칭면은 빼지 않는다" begin
        # 1/4 판: 최대 응력은 대칭면 x = 0과 구멍이 만나는 자리에 있다.
        plate = ShapeDifference(Box((0.02, 0.02, 0.005), (0.04, 0.04, 0.01)), Cylinder((0.0, 0.0, 0.005), (0.0, 0.0, 1.0), 0.01, 0.04))
        problem_for(mesh) = SolidProblem(mesh, LinearElastic(200e9, 0.3);
            supports=[FixedSupport(plane(mesh, axis, 0.0), [axis], (0.0, 0.0, 0.0)) for axis in 1:3],
            loads=[surface_load_from_force(plane(mesh, 1, 0.04), (1e4, 0.0, 0.0))])
        _, refinement = solve_stress_refined(problem_for, solid_mesh(plate, 0.005); max_refinements=2)
        @test isempty(refinement.exclusion.spots)
        @test refinement.steps[end].point[1] < 0.002
        @test refinement.steps[end].point[2] ≈ 0.01 rtol = 0.02
        supports = problem_for(solid_mesh(plate, 0.005)).supports
        @test !any(NuriSolid3D.restrains_tangent, supports)
    end

    @testset "직각 오목 모서리는 빼고 나머지를 잰다" begin
        bracket = ShapeUnion(Box((0.05, 0.01, 0.01), (0.1, 0.02, 0.02)), Box((0.01, 0.01, 0.05), (0.02, 0.02, 0.1)))
        problem_for(mesh) = SolidProblem(mesh, LinearElastic(200e9, 0.3);
            supports=[FixedSupport(plane(mesh, 3, 0.1), [1, 2, 3], (0.0, 0.0, 0.0))],
            loads=[surface_load_from_force(plane(mesh, 1, 0.1), (0.0, 0.0, -100.0))])
        _, refinement = solve_stress_refined(problem_for, solid_mesh(bracket, 0.01); max_refinements=1)
        @test refinement.exclusion.sharp_corners
        # 모서리는 x = 0.02, z = 0.02에 있다.
        spot = refinement.exclusion.spots[1]
        @test all(isapprox.(spot.point[[1, 3]], 0.02; atol=1e-9))
        final = refinement.steps[end]
        @test hypot(final.point[1] - 0.02, final.point[3] - 0.02) > refinement.exclusion.distance_m
        @test refinement.status == :limit
        @test length(refinement.steps) == 2
        # 뺄 거리가 너무 커서 남는 곳이 없으면 빼지 않고, 계속 커지는 응력이라고 알린다.
        _, growing = solve_stress_refined(problem_for, solid_mesh(bracket, 0.01); singular_distance_m=1.0)
        @test isempty(growing.exclusion.spots)
        @test growing.status == :growing
        @test startswith(growing.reason, "경고")
        # 이론: 요소를 반으로 줄일 때마다 2^0.4555 = 1.37배
        @test growing.steps[end].stress_pa / growing.steps[end - 1].stress_pa ≈ 2^0.4555 rtol = 0.03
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
        # 구멍 뚫린 판에는 응력이 무한대인 자리가 없다.
        @test isempty(result.stress_refinement.exclusion.spots)
        @test !occursin("Excluded", solid3d_summary(result))
        # 요소 크기를 정하면 자동으로 나누지 않는다.
        log = NuriCore.DecisionLog()
        @test !NuriSolid3D.wants_stress_refinement!(log, Dict{String, Any}("element_size" => 0.005))
        @test NuriSolid3D.wants_stress_refinement!(log, Dict{String, Any}("element_size" => 0.005, "stress_refinement" => true))
        @test_throws ArgumentError NuriSolid3D.wants_stress_refinement!(log, Dict{String, Any}("stress_refinement" => "yes"))
    end

    @testset "재료가 조금만 든 요소의 응력은 이웃 요소에서 잰다" begin
        # 안쪽을 둥글린 L자 (두께 12, 반지름 8 mm). h = 6 mm면 둥글기의 끝 (x = 18~20 mm)이 재료가 거의 없는 요소에 든다.
        corner = ShapeDifference(Box((0.016, 0.016, 0.006), (0.008, 0.008, 0.012)), Cylinder((0.02, 0.02, 0.006), (0.0, 0.0, 1.0), 0.008, 0.024))
        bracket = ShapeUnion([Box((0.06, 0.006, 0.006), (0.12, 0.012, 0.012)), Box((0.006, 0.03, 0.006), (0.012, 0.06, 0.012)), corner])
        mesh = solid_mesh(bracket, 0.006)
        sources = NuriSolid3D.stress_source_elements(mesh)
        fraction(position) = mesh.volume_fraction[mesh.active_elements[position]]
        @test !isempty(sources)
        @test all(position -> fraction(position) < 0.1, keys(sources))
        @test all(position -> fraction(position) >= 0.1, Iterators.flatten(values(sources)))
        problem_for(mesh) = SolidProblem(mesh, LinearElastic(200e9, 0.3); supports=[FixedSupport(plane(mesh, 1, 0.0), [1, 2, 3], (0.0, 0.0, 0.0))],
                                         loads=[surface_load_from_force(plane(mesh, 1, 0.12), (0.0, -100.0, 0.0))])
        _, refinement = solve_stress_refined(problem_for, mesh)
        @test refinement.status == :converged
        # 처음 격자의 값도 크게 벗어나지 않는다 (고치기 전에는 세 배가 넘었다).
        @test refinement.steps[1].stress_pa ≈ refinement.steps[end].stress_pa rtol = 0.15
        # 이웃이 모두 재료가 적으면 그 요소에서 그대로 잰다.
        sheet = solid_mesh(Box((0.05, 0.05, 0.0002), (0.1, 0.1, 0.0004)), 0.01)
        @test isempty(NuriSolid3D.stress_source_elements(sheet))
    end

    @testset "케이스 파일: 한쪽을 고정한 계단 모양 판 (CalculiX)" begin
        root = joinpath(@__DIR__, "..", "..", "..")
        case = NuriCore.load_case(joinpath(root, "examples", "solid3d", "stepped_plate_pull.toml"))
        case.params["geometry"]["step"] = joinpath(root, case.params["geometry"]["step"])
        # 벤치마크 S11이 끝까지 나눈다. 여기서는 세 번만 나눠 기록을 확인한다.
        case.params["mesh"]["max_refinements"] = 3
        result = NuriCore.run_case(case)
        exclusion = result.stress_refinement.exclusion
        stress_pa, point = largest_von_mises(result.solution, exclusion)
        @test stress_pa ≈ 2.144e8 rtol = 0.03
        @test hypot(point[1] + 0.03, point[2] - 0.005) ≈ 0.008 rtol = 1e-2
        @test displacement_at(result.solution, (0.06, 0.015, 0.005))[1] ≈ 5.4145e-5 rtol = 1e-2
        excluded = filter(decision -> decision.name == "result.excluded_stress", result.decisions.decisions)
        @test [decision.value for decision in excluded] == ["둥글기가 없는 오목한 모서리"]
        @test last_decision(result, "mesh.singular_distance").value ≈ 0.005
        summary = solid3d_summary(result)
        @test occursin("Max von Mises stress (뺀 자리 밖)", summary)
        @test occursin("Excluded: 둥글기가 없는 오목한 모서리", summary)
    end
end
