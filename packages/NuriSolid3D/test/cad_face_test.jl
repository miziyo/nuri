# CAD 면 번호로 주는 고정과 하중 시험 (작업 111): 넓이와 법선, 평면 방법과 비교, Lamé 해, 자동 판단, 케이스 파일.
@testset "CAD 면 번호 경계 조건" begin
    examples = joinpath(@__DIR__, "..", "..", "..", "examples")
    tube = read_step(joinpath(examples, "step", "quarter_tube.step"))
    tube_faces = boundary_faces(tube)
    steel = LinearElastic(200e9, 0.3)

    @testset "면마다 넓이가 맞고, 닫힌 표면의 법선 합은 0" begin
        mesh = solid_mesh(tube, 0.006)
        total = [0.0, 0.0, 0.0]
        for face in tube_faces.faces
            quadrature = face_quadrature(mesh, CadFaceSelector(tube_faces, [face.number]))
            @test face_area(quadrature) ≈ face.area_m2 rtol=1e-10
            for (weight, normal) in zip(quadrature.weights_m2, quadrature.normals)
                total .+= weight .* normal
            end
        end
        @test maximum(abs, total) < 1e-10 * 1e-3
    end

    @testset "평면은 좌표로 고른 면과 같은 해" begin
        plate = read_step(joinpath(examples, "step", "plate_hole.step"))
        catalog = boundary_faces(plate)
        number(direction) = only(face.number for face in catalog.faces
                                 if face.kind == "plane" && all(isapprox.(face.direction, direction; atol=1e-9)))
        mesh = solid_mesh(plate, 0.01)
        solve(fixed, load) = solve_linear(SolidProblem(mesh, steel;
            supports=[FixedSupport(face_quadrature(mesh, fixed), [1, 2, 3], (0.0, 0.0, 0.0))],
            loads=[surface_load_from_pressure(face_quadrature(mesh, load), 1e5)]))[1]
        by_plane = solve(FaceSelector(1, -0.05), FaceSelector(3, 0.005))
        by_number = solve(CadFaceSelector(catalog, number((-1.0, 0.0, 0.0))), CadFaceSelector(catalog, number((0.0, 0.0, 1.0))))
        tip = (0.049, 0.0, 0.0)
        # 좌표 방법은 구멍 가장자리를 잘게 나눠 근사하므로 하중 넓이가 조금 다르다.
        @test displacement_at(by_number, tip)[3] ≈ displacement_at(by_plane, tip)[3] rtol=1e-4
    end

    @testset "풀 형상에 남은 부분만 센다" begin
        # 관의 z = 10 mm 끝면에서 원기둥 (반지름 5 mm) 자리를 뺀다.
        cut = ShapeDifference(tube, Cylinder((0.021, 0.021, 0.01), (0.0, 0.0, 1.0), 0.005, 0.008))
        mesh = solid_mesh(cut, 0.005)
        top = only(face for face in tube_faces.faces if face.kind == "plane" && face.direction[3] > 0.5)
        quadrature = face_quadrature(mesh, CadFaceSelector(boundary_faces(cut), [top.number]))
        @test face_area(quadrature) ≈ top.area_m2 - pi * 0.005^2 rtol=2e-3
        # 풀 형상에 없는 면은 오류다.
        far = solid_mesh(Box((1.0, 1.0, 1.0), (0.1, 0.1, 0.1)), 0.05)
        @test_throws ArgumentError face_quadrature(far, CadFaceSelector(tube_faces, [1]))
    end

    @testset "표본이 놓치는 얇은 조각도 요소가 된다" begin
        # 길이 0.302 m, h = 0.1 m: 마지막 요소에 두께 0.02 h만 걸친다. 0.398 m이면 마지막 요소의 0.02 h만 비어 있다.
        # 상자 모서리의 가장 작은 부분 칸 (h/8)은 평면 하나로 근사하므로 부피 비율이 5e-4까지 다르다.
        for (length_m, last_fraction, count) in ((0.302, 0.02, 4), (0.398, 0.98, 4))
            mesh = solid_mesh(Box((length_m / 2, 0.05, 0.05), (length_m, 0.1, 0.1)), 0.1)
            @test length(mesh.active_elements) == count
            @test mesh.state == [:inside, :inside, :inside, :cut]
            @test mesh.volume_fraction[4] ≈ last_fraction atol=1e-3
        end
        mesh = solid_mesh(tube, 0.0025)
        @test sum(mesh.volume_fraction) * 0.0025^3 ≈ enclosed_volume(tube) rtol=3e-3
    end

    @testset "굽은 면의 압력과 고정: 두꺼운 관 (Lamé)" begin
        inner, outer = 0.02, 0.04
        lame = steel.lame_lambda_pa
        shear = steel.shear_modulus_pa
        pressure = 100e6
        mesh = solid_mesh(tube, 0.005)
        face(numbers) = face_quadrature(mesh, CadFaceSelector(tube_faces, numbers))
        bore = only(entry.number for entry in tube_faces.faces if entry.is_hole)
        outside = only(entry.number for entry in tube_faces.faces if entry.kind == "cylinder" && !entry.is_hole)
        plane(axis) = [entry.number for entry in tube_faces.faces if entry.kind == "plane" && abs(entry.direction[axis]) > 0.5]
        symmetry = [FixedSupport(face(plane(axis)), [axis], (0.0, 0.0, 0.0)) for axis in 1:3]
        radial(solution, r, degrees) = begin
            u = displacement_at(solution, (r * cosd(degrees), r * sind(degrees), 0.005))
            u[1] * cosd(degrees) + u[2] * sind(degrees)
        end

        # u = A r + B/r, σ_r = 2(λ + μ) A − 2μ B/r². 안쪽 압력: σ_r(a) = −p, σ_r(b) = 0.
        problem = SolidProblem(mesh, steel; supports=symmetry, loads=[surface_load_from_pressure(face([bore]), pressure)])
        solution, _ = solve_linear(problem)
        B = pressure / (2 * shear * (1 / inner^2 - 1 / outer^2))
        A = 2 * shear * B / outer^2 / (2 * (lame + shear))
        for r in (0.02001, 0.03, 0.03999), degrees in (10, 45, 70)
            @test radial(solution, r, degrees) ≈ A * r + B / r rtol=3e-3
        end
        # 최대 변위는 형상 안의 값이다 (안쪽 벽). 형상 밖 절점의 큰 값을 세지 않는다.
        largest, point = max_displacement(solution)
        @test largest ≈ A * inner + B / inner rtol=5e-3
        @test hypot(point[1], point[2]) < 0.022
        # 변형률 0.1%, 회전 거의 0: 큰 변형을 켜지 않아야 한다. 큰 변형으로 풀어도 거의 같다.
        assessment = assess_geometric_nonlinearity(solution)
        @test !assessment.needed
        @test assessment.estimate < 0.002
        nonlinear = solve_large_deformation(problem)
        @test radial(nonlinear, 0.02001, 45) ≈ radial(solution, 0.02001, 45) rtol=2e-3

        # 안쪽 벽 고정, 바깥 압력: u(a) = 0, σ_r(b) = −p.
        held = SolidProblem(mesh, steel; supports=[symmetry; FixedSupport(face([bore]), [1, 2, 3], (0.0, 0.0, 0.0))],
                            loads=[surface_load_from_pressure(face([outside]), pressure)])
        held_solution, _ = solve_linear(held)
        A = -pressure / (2 * (lame + shear) + 2 * shear * inner^2 / outer^2)
        B = -A * inner^2
        for r in (0.03, 0.03999), degrees in (10, 45, 70)
            @test radial(held_solution, r, degrees) ≈ A * r + B / r rtol=1e-2
        end
    end

    @testset "구멍 가장자리 최대 응력 (CalculiX)" begin
        # 구멍 뚫린 판을 100 MPa로 당긴다. 기준: benchmarks/calculix/solid3d_plate_hole/README.md
        plate = read_step(joinpath(examples, "step", "plate_hole.step"))
        catalog = boundary_faces(plate)
        mesh = solid_mesh(plate, 0.005)
        face(numbers) = face_quadrature(mesh, CadFaceSelector(catalog, numbers))
        problem = SolidProblem(mesh, steel; supports=[FixedSupport(face([number]), [axis], (0.0, 0.0, 0.0))
                                                      for (number, axis) in ((1, 1), (2, 2), (5, 3))],
                               loads=[surface_load_from_pressure(face([6]), -100e6)])
        solution, _ = solve_linear(problem)
        stress_pa, point = largest_von_mises(solution)
        @test stress_pa ≈ 3.1995e8 rtol=0.06
        @test stress_pa == max_von_mises(solution)
        # 자리는 구멍 벽이고, 당기는 방향 (x)에 수직인 곳이다.
        @test hypot(point[1] + 0.02, point[2] - 0.005) ≈ 0.008 rtol=2e-3
        @test abs(point[1] + 0.02) < 0.002
        @test displacement_at(solution, (0.05, 0.03, 0.005))[1] ≈ 5.53255e-5 rtol=1e-3
    end

    @testset "특징을 지운 형상에서 지우지 않은 면" begin
        # 고정이나 하중을 준 면에 닿은 특징은 지우지 않는다. 그 면은 원래 모형의 면 전체를 그대로 적분한다.
        beam = read_step(joinpath(examples, "step", "beam_tabs.step"))
        catalog = boundary_faces(beam)
        scan = NuriGeometry.detect_features(beam; feature_radius_m=0.012)
        mesh = solid_mesh(NuriGeometry.defeature(scan, [feature.id for feature in scan.features]), 0.01)
        checked, whole = [face_quadrature(mesh, CadFaceSelector(catalog, [6]); is_untouched=known) for known in (false, true)]
        @test face_area(whole) ≈ 0.0025 rtol=1e-9
        @test face_area(checked) ≈ face_area(whole) rtol=1e-3
    end

    @testset "케이스 파일의 faces" begin
        step_path = joinpath(examples, "step", "quarter_tube.step")
        params() = Dict{String, Any}(
            "geometry" => Dict{String, Any}("step" => step_path),
            "material" => Dict{String, Any}("youngs_modulus" => 200e9, "poisson_ratio" => 0.3),
            "mesh" => Dict{String, Any}("element_size" => 0.008),
            "fixed" => Any[Dict{String, Any}("faces" => [3, 5])],
            "load" => Any[Dict{String, Any}("faces" => [6], "pressure" => 1e6)])
        log = NuriCore.DecisionLog()
        problem = solid_problem_from_params(params(); log=log)
        @test length(problem.boundary_faces) == 2
        report = NuriCore.decision_report(log)
        @test occursin("fixed.1.faces", report)
        @test occursin("cylinder hole 1개", report)
        # 고정·하중 면 근처는 defeaturing에서 보호한다.
        protection = NuriSolid3D.face_protection(tube, problem.boundary_faces[2], "하중 면")
        @test signed_distance(protection.shape, (0.02, 0.0, 0.005)) < 1e-5
        @test signed_distance(protection.shape, (0.03, 0.0, 0.005)) ≈ 0.01 rtol=1e-3
        @test NuriSolid3D.on_face(problem.boundary_faces[2], (0.0, 0.02, 0.005), 1e-5)
        @test !NuriSolid3D.on_face(problem.boundary_faces[2], (0.0, 0.03, 0.005), 1e-5)

        unknown = params()
        unknown["load"][1]["faces"] = [7]
        @test_throws ArgumentError solid_problem_from_params(unknown)
        both = params()
        both["load"][1]["face"] = "x_min"
        @test_throws ArgumentError solid_problem_from_params(both)
        box = params()
        box["geometry"] = Dict{String, Any}("type" => "box", "center" => [0.0, 0.0, 0.0], "size" => [0.1, 0.1, 0.1])
        @test_throws ArgumentError solid_problem_from_params(box)
    end
end
