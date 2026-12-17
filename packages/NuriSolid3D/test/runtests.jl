# NuriSolid3D 단위 시험: 요소, 풀이기, 격자, 면 적분, 조각 시험, 큰 변형 해석해, 자동 판단 기록, 케이스 파일.

using Test
using LinearAlgebra
using SparseArrays
using NuriCore
using NuriGeometry
using NuriSolid3D

# 이름이 같은 판단 가운데 마지막 것.
function last_decision(result, name)
    return last(filter(decision -> decision.name == name, result.decisions.decisions))
end

@testset "NuriSolid3D" begin
    @testset "Q2 형상 함수" begin
        values, gradients = q2_shape(0.3, -0.7, 0.45, 0.2)
        @test sum(values) ≈ 1.0 atol = 1e-14
        @test maximum(abs, sum(gradients; dims=1)) < 1e-12
        # 절점에서 크로네커 성질: N_a(ξ_b) = δ_ab.
        node_positions = (-1.0, 0.0, 1.0)
        values_at_node, _ = q2_shape(node_positions[3], node_positions[1], node_positions[2], 1.0)
        @test values_at_node[3 + 3 * 0 + 9 * 1] ≈ 1.0
        @test sum(abs, values_at_node) ≈ 1.0
    end

    @testset "스카이라인 LDLᵀ" begin
        N = 60
        pattern = sprand(N, N, 0.08) + sparse(1.0I, N, N)
        matrix = pattern + transpose(pattern) + N * sparse(1.0I, N, N)
        rhs = collect(range(-1.0, 1.0; length=N))
        factorization = factorize_stiffness(SkylineLDLT(), matrix)
        @test solve_factored(factorization, rhs) ≈ Matrix(matrix) \ rhs rtol = 1e-12
        @test negative_pivot_count(factorization) == 0
        indefinite = matrix - (N + 40) * sparse(1.0I, N, N)
        factorization = factorize_stiffness(SkylineLDLT(), indefinite)
        @test negative_pivot_count(factorization) == count(<(0), eigvals(Symmetric(Matrix(indefinite))))
        @test_throws ArgumentError factorize_stiffness(SkylineLDLT(), spzeros(3, 3))
    end

    @testset "배경 격자와 부피 적분" begin
        box = Box((0.5, 0.05, 0.05), (1.0, 0.1, 0.1))
        mesh = solid_mesh(box, 0.05)
        @test mesh.dims == (20, 2, 2)
        @test all(mesh.state[element] == :inside for element in mesh.active_elements)
        @test mesh.node_count == 41 * 5 * 5
        # 원기둥 (잘린 요소): Σ w_q (α 부분 포함) ≈ πR²L.
        cylinder = Cylinder((0.5, 0.0, 0.0), (1.0, 0.0, 0.0), 0.05, 1.0)
        mesh = solid_mesh(cylinder, 0.025)
        rules = mesh_quadrature(mesh)
        volume = sum(sum(rule.weights_m3) for rule in rules)
        @test volume ≈ pi * 0.05^2 * 1.0 rtol = 2e-3
        @test any(mesh.state[element] == :cut for element in mesh.active_elements)
        @test_throws ArgumentError solid_mesh(box, -1.0)
    end

    @testset "면 적분" begin
        box = Box((0.5, 0.05, 0.05), (1.0, 0.1, 0.1))
        mesh = solid_mesh(box, 0.05)
        face = face_quadrature(mesh, bounding_face(box, "x_max"))
        @test face_area(face) ≈ 0.01 rtol = 1e-12
        @test all(normal == (1.0, 0.0, 0.0) for normal in face.normals)
        cylinder = Cylinder((0.5, 0.0, 0.0), (1.0, 0.0, 0.0), 0.05, 1.0)
        mesh = solid_mesh(cylinder, 0.025)
        face = face_quadrature(mesh, bounding_face(cylinder, "x_min"))
        @test face_area(face) ≈ pi * 0.05^2 rtol = 5e-3
        @test all(normal == (-1.0, 0.0, 0.0) for normal in face.normals)
        @test_throws ArgumentError face_quadrature(mesh, FaceSelector(1, 5.0))
        @test_throws ArgumentError bounding_face(cylinder, "left")
    end

    # 막대 인장 (ν = 0): 응력이 고르므로 uₓ = σ x / E. 격자를 형상에 맞추지 않아 잘린 요소가 생긴다.
    @testset "조각 시험: 고른 인장 (잘린 요소)" begin
        bar = Box((0.25, 0.0, 0.0), (0.5, 0.1, 0.1))
        mesh = solid_mesh(bar, 0.0375; origin=(-0.01, -0.06, -0.06))
        @test any(mesh.state[element] == :cut for element in mesh.active_elements)
        E = 70e9
        stress_pa = 1e6
        support = FixedSupport(face_quadrature(mesh, bounding_face(bar, "x_min")), [1, 2, 3], (0.0, 0.0, 0.0))
        load = surface_load_from_pressure(face_quadrature(mesh, bounding_face(bar, "x_max")), -stress_pa)
        problem = SolidProblem(mesh, LinearElastic(E, 0.0); supports=[support], loads=[load])
        solution, _ = solve_linear(problem)
        expected_m = stress_pa * 0.5 / E
        # 잘린 면의 위치 오차 (부분 칸 적분) 때문에 정확히 맞지 않는다: 허용 0.3%.
        @test displacement_at(solution, (0.5, 0.0, 0.0))[1] ≈ expected_m rtol = 3e-3
        @test displacement_at(solution, (0.25, 0.03, -0.02))[1] ≈ expected_m / 2 rtol = 3e-3
        # 잘린 요소의 가상 영역은 무르므로 경계 가까운 응력은 덜 정확하다: 허용 5%.
        @test max_von_mises(solution) ≈ stress_pa rtol = 0.05
    end

    # 큰 변형 인장 (ν = 0, St. Venant–Kirchhoff): 늘어남 기울기 g = u'에 대해
    # P = (1 + g) E (g + g²/2) = t. 끝 변위 = g L.
    @testset "큰 변형 인장 해석해" begin
        bar = Box((0.25, 0.025, 0.025), (0.5, 0.05, 0.05))
        mesh = solid_mesh(bar, 0.025)
        E = 1e9
        traction_pa = 0.05 * E
        support = FixedSupport(face_quadrature(mesh, bounding_face(bar, "x_min")), [1, 2, 3], (0.0, 0.0, 0.0))
        load = surface_load_from_pressure(face_quadrature(mesh, bounding_face(bar, "x_max")), -traction_pa)
        problem = SolidProblem(mesh, LinearElastic(E, 0.0); supports=[support], loads=[load])
        solution = solve_large_deformation(problem)
        # 뉴턴으로 3차 식을 푼다.
        stretch_slope = 0.05
        for iteration in 1:50
            residual = (1 + stretch_slope) * E * (stretch_slope + stretch_slope^2 / 2) - traction_pa
            slope_derivative = E * (stretch_slope + stretch_slope^2 / 2) + (1 + stretch_slope) * E * (1 + stretch_slope)
            stretch_slope -= residual / slope_derivative
        end
        @test displacement_at(solution, (0.5, 0.025, 0.025))[1] ≈ stretch_slope * 0.5 rtol = 1e-4
        @test solution.nonlinear
        @test solution.newton_iterations >= 2
    end

    @testset "자동 판단과 기록" begin
        beam = Box((0.5, 0.025, 0.025), (1.0, 0.05, 0.05))
        mesh = solid_mesh(beam, 0.05)
        E = 1e9
        inertia_m4 = 0.05^4 / 12
        support = FixedSupport(face_quadrature(mesh, bounding_face(beam, "x_min")), [1, 2, 3], (0.0, 0.0, 0.0))
        tip = face_quadrature(mesh, bounding_face(beam, "x_max"))
        function cantilever(deflection_ratio)
            force_n = deflection_ratio * 3 * E * inertia_m4
            return SolidProblem(mesh, LinearElastic(E, 0.3); supports=[support],
                                loads=[surface_load_from_force(tip, (0.0, 0.0, -force_n))])
        end
        small = solve_static(cantilever(0.001))
        @test !small.solution.nonlinear
        @test !small.assessment.needed
        @test last_decision(small, "analysis.geometric_nonlinearity").mode == :auto
        @test last_decision(small, "analysis.geometric_nonlinearity").value == "off"
        @test last_decision(small, "analysis.geometric_nonlinearity").estimate ≈ small.assessment.estimate

        large = solve_static(cantilever(0.2))
        @test large.solution.nonlinear
        @test large.assessment.needed
        @test last_decision(large, "analysis.geometric_nonlinearity").value == "on"
        @test occursin("큰 변형 해석을 켬", last_decision(large, "analysis.geometric_nonlinearity").reason)
        # 큰 변형은 끝 처짐을 줄인다 (끝이 안으로 당겨지며 회전).
        linear_tip = displacement_at(large.linear_solution, (1.0, 0.025, 0.025))[3]
        nonlinear_tip = displacement_at(large.solution, (1.0, 0.025, 0.025))[3]
        @test abs(nonlinear_tip) < abs(linear_tip)

        # 사용자가 끄면 선형 해를 쓰되 추천을 남긴다.
        user_off = solve_static(cantilever(0.2); geometric_nonlinearity="off")
        @test !user_off.solution.nonlinear
        @test user_off.decisions.decisions[1].mode == :user
        @test user_off.decisions.decisions[1].name == "analysis.geometric_nonlinearity"
        @test last_decision(user_off, "analysis.geometric_nonlinearity").mode == :suggest
        @test_throws ArgumentError solve_static(cantilever(0.2); geometric_nonlinearity="maybe")
        @test_throws ArgumentError SolidProblem(mesh, LinearElastic(E, 0.3))
        @test_throws ArgumentError LinearElastic(E, 0.5)
    end

    # 고정-자유 기둥 (단면 0.05 × 0.05, L = 1): Euler 하중 P_cr = π²EI/(4L²). 하중 P = P_cr/2이면 λ₁ ≈ 2.
    @testset "선형 좌굴 하중 계수" begin
        column = Box((0.025, 0.025, 0.5), (0.05, 0.05, 1.0))
        mesh = solid_mesh(column, 0.025)
        E = 1e9
        critical_force_n = pi^2 * E * 0.05^4 / 12 / 4
        support = FixedSupport(face_quadrature(mesh, bounding_face(column, "z_min")), [1, 2, 3], (0.0, 0.0, 0.0))
        top = face_quadrature(mesh, bounding_face(column, "z_max"))
        compressed = SolidProblem(mesh, LinearElastic(E, 0.3); supports=[support],
                                  loads=[surface_load_from_force(top, (0.0, 0.0, -0.5 * critical_force_n))])
        linear_solution, _ = solve_linear(compressed)
        geometric = geometric_stiffness(compressed, linear_solution.u)
        @test maximum(abs, geometric - transpose(geometric)) <= 1e-9 * maximum(abs, geometric)
        buckling = linear_buckling(linear_solution; mode_count=2)
        @test buckling.load_factors[1] ≈ 2.0 rtol = 5e-3
        @test buckling.load_factors[2] ≈ 2.0 rtol = 5e-3   # 정사각 단면: 두 방향 모드가 같다
        warning, reason = buckling_reason(buckling)
        @test warning
        @test occursin("2.0배", reason)
        # 인장이면 좌굴하지 않는다.
        stretched = SolidProblem(mesh, LinearElastic(E, 0.3); supports=[support],
                                 loads=[surface_load_from_force(top, (0.0, 0.0, 0.5 * critical_force_n))])
        tension_buckling = linear_buckling(solve_linear(stretched)[1])
        @test isempty(tension_buckling.load_factors)
        @test !buckling_reason(tension_buckling)[1]
        # solve_static 기록과 끄기.
        result = solve_static(compressed)
        @test last_decision(result, "analysis.buckling_check").mode == :auto
        factor_decision = last_decision(result, "analysis.buckling_load_factor")
        @test factor_decision.value ≈ 2.0 rtol = 5e-3
        @test startswith(factor_decision.reason, "경고")
        skipped = solve_static(compressed; buckling_check="off")
        @test skipped.buckling === nothing
        @test isempty(filter(decision -> decision.name == "analysis.buckling_load_factor", skipped.decisions.decisions))
        @test_throws ArgumentError solve_static(compressed; buckling_check="maybe")
        @test_throws ArgumentError linear_buckling(linear_solution; mode_count=20)
    end

    @testset "케이스 파일" begin
        mktempdir() do directory
            vtk_path = joinpath(directory, "beam.vtk")
            case_path = joinpath(directory, "beam.toml")
            write(case_path, """
                [case]
                name = "beam"
                solver = "solid3d_static"
                [[geometry.shapes]]
                type = "box"
                center = [0.5, 0.025, 0.025]
                size = [1.0, 0.05, 0.05]
                [material]
                youngs_modulus = 1e9
                poisson_ratio = 0.3
                density = 1000.0
                [mesh]
                element_size = "auto"
                [[fixed]]
                face = "x_min"
                [[load]]
                face = "x_max"
                force = [0.0, 0.0, -20.0]
                [body]
                gravity = [0.0, 0.0, -9.81]
                [analysis]
                geometric_nonlinearity = "auto"
                [output]
                vtk = "$(escape_string(vtk_path))"
                """)
            case = load_case(case_path)
            result = run_case(case)
            @test result isa StaticResult
            @test result.solution.nonlinear
            summary = result_summary(case, result)
            @test occursin("[auto] mesh.element_size", summary)
            @test occursin("[auto] analysis.geometric_nonlinearity = \"on\"", summary)
            @test occursin("analysis.buckling_load_factor", summary)
            @test isfile(vtk_path)
            @test occursin("VECTORS displacement double", read(vtk_path, String))
        end
    end
end
