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
        @test collect(NuriSolid3D.q2_values((0.3, -0.7, 0.45))) ≈ values atol = 1e-15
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
        indefinite = matrix - (N + 40) * sparse(1.0I, N, N)
        for solver in (SkylineLDLT(), MultifrontalLDLT(leaf_size=10), MultifrontalLDLT())
            factorization = factorize_stiffness(solver, matrix)
            @test solve_factored(factorization, rhs) ≈ Matrix(matrix) \ rhs rtol = 1e-12
            @test negative_pivot_count(factorization) == 0
            factorization = factorize_stiffness(solver, indefinite)
            @test negative_pivot_count(factorization) == count(<(0), eigvals(Symmetric(Matrix(indefinite))))
            @test_throws ArgumentError factorize_stiffness(solver, spzeros(3, 3))
        end
    end

    @testset "다중 프런트 분해: 격자 행렬과 떨어진 덩어리" begin
        # 3차원 7점 라플라스 두 덩어리 (서로 이어지지 않음), 성분 2개씩: 분리 집합, 여러 뿌리, 열 묶음을 모두 지난다.
        line(n) = spdiagm(0 => fill(2.0, n), 1 => fill(-1.0, n - 1), -1 => fill(-1.0, n - 1))
        unit(n) = sparse(1.0I, n, n)
        laplace(a, b, c) = kron(line(a), unit(b), unit(c)) + kron(unit(a), line(b), unit(c)) + kron(unit(a), unit(b), line(c))
        grid = blockdiag(laplace(9, 8, 7), laplace(6, 5, 4))
        matrix = kron(grid, sparse([2.0 0.5; 0.5 1.0]))
        exact = sin.(1:size(matrix, 1))
        for leaf_size in (1, 20, 96, 10_000)
            factorization = factorize_stiffness(MultifrontalLDLT(leaf_size=leaf_size), matrix)
            @test sort(factorization.permutation) == 1:size(matrix, 1)
            @test solve_factored(factorization, matrix * exact) ≈ exact rtol = 1e-10
        end
        # CPU 여러 개로 나눠 소거해도 답이 같다.
        solver = MultifrontalLDLT(leaf_size=20)
        serial, divided = [NuriSolid3D.elimination_plan(solver, matrix; thread_count=count) for count in (1, 4)]
        @test isempty(serial.subtrees)
        @test length(divided.subtrees) > 4
        @test sort(vcat(divided.subtrees..., divided.top_nodes)) == eachindex(divided.tree)
        serial_u, divided_u = [solve_factored(factorize_stiffness(solver, matrix, plan), exact) for plan in (serial, divided)]
        @test divided_u ≈ serial_u rtol = 1e-12
        @test solve_factored(factorize_stiffness(solver, matrix, divided), [exact 2 .* exact]) ≈ [serial_u 2 .* serial_u] rtol = 1e-12
        singular = copy(matrix)
        singular[:, 1] .= 0.0
        singular[1, :] .= 0.0
        @test_throws ArgumentError factorize_stiffness(solver, singular, divided)
        shifted = matrix - 1.5 * sparse(1.0I, size(matrix)...)
        @test negative_pivot_count(factorize_stiffness(MultifrontalLDLT(leaf_size=20), shifted)) ==
              negative_pivot_count(factorize_stiffness(SkylineLDLT(), shifted))
        @test_throws ArgumentError MultifrontalLDLT(leaf_size=0)
        # 0이 아닌 자리가 같으면 값이 달라도 소거 순서를 다시 쓴다. 자리가 바뀌면 새로 찾는다.
        plan = NuriSolid3D.elimination_plan(solver, matrix)
        @test NuriSolid3D.elimination_plan(solver, 2 .* matrix) === plan
        corner = sparse([1, size(matrix, 1)], [size(matrix, 1), 1], [0.1, 0.1], size(matrix)...)
        joined = matrix + corner
        @test NuriSolid3D.elimination_plan(solver, joined) !== plan
        @test solve_factored(factorize_stiffness(solver, joined), joined * exact) ≈ exact rtol = 1e-10
    end

    @testset "부분 공간에 새 방향 붙이기" begin
        N = 200
        mass = spdiagm(0 => 1.0 .+ (1:N) ./ 10, 1 => fill(0.3, N - 1), -1 => fill(0.3, N - 1))
        basis, mass_basis = NuriSolid3D.orthonormal_block(NuriSolid3D.sine_vectors(N, 1:6), zeros(N, 0), zeros(N, 0), mass)
        # 첫 벡터는 V 안에 있고, 둘째 벡터는 V에서 1e-6만 벗어난다.
        block = [basis[:, 1] basis[:, 2] .+ 1e-6 .* cos.(1:N) cos.(2 .* (1:N))]
        fresh, products = NuriSolid3D.orthonormal_block(block, basis, mass_basis, mass, mass * block)
        joined = [basis fresh]
        @test size(fresh, 2) == 2
        @test transpose(joined) * mass * joined ≈ I(8) atol = 1e-12
        @test products ≈ mass * fresh rtol = 1e-12
    end

    @testset "똑같이 잘린 요소는 적분점을 함께 쓴다" begin
        # 옆에 상자가 붙은 긴 관. 축을 따라 단면이 같은 자리의 요소는 묶이고, 상자와 끝면에 닿은 요소는 따로 잰다.
        pipe = ShapeDifference(Cylinder((0.0, 0.0, 0.5), (0.0, 0.0, 1.0), 0.05, 1.0), Cylinder((0.0, 0.0, 0.5), (0.0, 0.0, 1.0), 0.03, 1.1))
        mesh = solid_mesh(ShapeUnion(pipe, Box((0.06, 0.0, 0.52), (0.05, 0.03, 0.07))), 0.024)
        region = NuriSolid3D.shape_region(mesh)
        groups = NuriSolid3D.equally_cut_elements(mesh, region, filter(element -> mesh.state[element] == :cut, mesh.active_elements))
        @test maximum(length, groups) >= 30
        @test length(groups) < length(mesh.active_elements) / 4
        rules = NuriSolid3D.mesh_quadrature(mesh)
        for group in groups, element in (group[1], group[end])
            alone = NuriSolid3D.element_quadrature(mesh, element)
            shared = rules[findfirst(==(element), mesh.active_elements)]
            @test shared.weights_m3 ≈ alone.weights_m3 rtol = 1e-9
            @test shared.is_physical == alone.is_physical
        end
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
        @test_throws ArgumentError linear_buckling(linear_solution; mode_count=0)
        # 범위를 정하면 그 안의 λ만 찾는다.
        @test isempty(linear_buckling(linear_solution; max_load_factor=1.9).load_factors)
        @test length(linear_buckling(linear_solution; mode_count=5, max_load_factor=3.0).load_factors) == 2
        @test occursin("1.9배", buckling_reason(linear_buckling(linear_solution; max_load_factor=1.9))[2])
    end

    @testset "좌굴: 첫 블록에 음의 모드만 있어도 양의 모드를 찾는다" begin
        first_block = Matrix(qr(NuriSolid3D.sine_vectors(16, 1:8)).Q)
        load_matrix = sparse(Symmetric(2.0 * I(16) - 3.0 * first_block * transpose(first_block)))
        rows, columns, _ = findnz(load_matrix)
        stiffness = SparseMatrixCSC(16, 16, load_matrix.colptr, rows, Float64.(rows .== columns))
        for negligible in (0.0, 1.0)
            pairs = NuriSolid3D.largest_positive_eigenpairs(MultifrontalLDLT(), stiffness, load_matrix, 2;
                                                            negligible=negligible, tolerance=1e-6, max_iterations=20)
            @test pairs.values ≈ [2.0, 2.0]
        end
    end

    @testset "좌굴: 잘린 요소의 빈 자리에 가짜 모드가 없다" begin
        # 요소 경계와 어긋난 둥근 기둥. P = P_cr / 2이면 λ = 2이고, 셋째 모드는 약 9배인 18이다.
        column = Cylinder((0.0, 0.0, 0.5), (0.0, 0.0, 1.0), 0.025, 1.0)
        mesh = solid_mesh(column, 0.03; origin=(-0.0371, -0.0313, 0.0))
        E = 1e9
        force_n = pi^2 * E * (pi * 0.025^4 / 4) / 4 / 2
        end_face(value) = face_quadrature(mesh, FaceSelector(3, value))
        problem = SolidProblem(mesh, LinearElastic(E, 0.3); supports=[FixedSupport(end_face(0.0), [1, 2, 3], (0.0, 0.0, 0.0))],
                               loads=[surface_load_from_force(end_face(1.0), (0.0, 0.0, -force_n))])
        factors = linear_buckling(solve_linear(problem)[1]; mode_count=3).load_factors
        @test factors[1] ≈ 2.0 rtol = 5e-3
        @test factors[2] ≈ 2.0 rtol = 5e-3
        @test factors[3] ≈ 18.0 rtol = 0.02
    end

    # 외팔보 0.2 × 0.05 × 0.05 m (끝 하중), 끝 근처의 옆 탭 (돌기)과 가로 구멍 (구멍).
    defeaturing_beam = ShapeDifference(ShapeUnion(Box((0.1, 0.025, 0.025), (0.2, 0.05, 0.05)),
                                                  Box((0.15, 0.0575, 0.025), (0.006, 0.015, 0.006))),
                                       Cylinder((0.16, 0.025, 0.025), (0.0, 1.0, 0.0), 0.004, 0.1))
    beam_origin = bounding_box(defeaturing_beam).lo
    function beam_problem_for(shape)
        mesh = solid_mesh(shape, 0.0125; origin=beam_origin)
        support = FixedSupport(face_quadrature(mesh, FaceSelector(1, 0.0)), [1, 2, 3], (0.0, 0.0, 0.0))
        load = surface_load_from_force(face_quadrature(mesh, FaceSelector(1, 0.2)), (0.0, 0.0, -1000.0))
        return SolidProblem(mesh, LinearElastic(200e9, 0.3); supports=[support], loads=[load])
    end
    tip_goal = RegionAverageDisplacement(Box((0.195, 0.025, 0.025), (0.01, 0.05, 0.05)), (0.0, 0.0, 2.0); name="tip")

    @testset "목표값과 쌍대 해" begin
        problem = beam_problem_for(defeaturing_beam)
        solution, factorization = solve_linear(problem)
        evaluation = evaluate_solid_goal(tip_goal, solution, factorization)
        @test tip_goal.direction == (0.0, 0.0, 1.0)
        @test evaluation.value < 0
        @test evaluation.value ≈ displacement_at(solution, (0.2, 0.025, 0.025))[3] rtol = 0.05
        # 쌍대 항등식: Q = jᵀu = zᵀ K u = zᵀ f.
        @test dot(evaluation.dual, problem.external_force .+ problem.penalty_force) ≈ evaluation.value rtol = 1e-8
        # p-노름 응력의 미분: 중심 차분과 비교한다.
        stress_goal = RegionStressPNorm(Box((0.05, 0.025, 0.0025), (0.02, 0.05, 0.005)))
        value, load = NuriSolid3D.goal_value_and_load(stress_goal, solution)
        @test 0 < value <= max_von_mises(solution)
        perturbation = [1e-11 * sin(17.0 * index) for index in eachindex(solution.u)]
        plus = NuriSolid3D.SolidSolution(problem, solution.u .+ perturbation, false, 1, 1)
        minus = NuriSolid3D.SolidSolution(problem, solution.u .- perturbation, false, 1, 1)
        difference = (NuriSolid3D.goal_value_and_load(stress_goal, plus)[1] -
                      NuriSolid3D.goal_value_and_load(stress_goal, minus)[1]) / 2
        @test difference ≈ dot(load, perturbation) rtol = 1e-4
        @test_throws ArgumentError RegionAverageDisplacement(Box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0)), (0.0, 0.0, 0.0))
        @test_throws ArgumentError RegionStressPNorm(Box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0)); exponent=0.5)
        @test_throws ArgumentError evaluate_solid_goal(
            RegionAverageDisplacement(Box((5.0, 5.0, 5.0), (0.1, 0.1, 0.1)), (1.0, 0.0, 0.0)), solution, factorization)
    end

    @testset "특징 영향 추정" begin
        scan = detect_features(defeaturing_beam; feature_radius_m=0.008)
        @test sort([feature.kind for feature in scan.features]) == [:cavity, :protrusion]
        _, full_evaluation = let problem = beam_problem_for(defeaturing_beam)
            solution, factorization = solve_linear(problem)
            solution, evaluate_solid_goal(tip_goal, solution, factorization)
        end
        for feature in scan.features
            problem0 = beam_problem_for(defeature(scan, [feature.id]))
            solution0, factorization0 = solve_linear(problem0)
            evaluation0 = evaluate_solid_goal(tip_goal, solution0, factorization0)
            impact = solid_feature_impact(problem0, defeaturing_beam, solution0, evaluation0, scan, feature)
            actual = full_evaluation.value - evaluation0.value
            # 끝 근처 작은 특징: 실제 영향 < 0.1%, 추정은 같은 부호, 실제 ≤ 상한.
            @test impact.reliable
            @test impact.kind == feature.kind
            @test abs(actual) / abs(evaluation0.value) < 1e-3
            @test abs(actual) <= impact.bound
            @test 0.3 <= impact.estimate / actual <= 3.0
        end
        # 판단: 추천 모드는 형상을 그대로 두고, 자동 모드는 영향이 작은 두 특징을 지운다.
        log = NuriCore.DecisionLog()
        suggestion = plan_solid_defeaturing!(log, beam_problem_for, tip_goal, scan; tolerance=0.05, mode="suggest")
        @test !suggestion.applied
        @test suggestion.removed == [1, 2]
        @test suggestion.shape === defeaturing_beam
        @test any(decision -> decision.name == "feature.1.impact", log.decisions)
        log = NuriCore.DecisionLog()
        automatic = plan_solid_defeaturing!(log, beam_problem_for, tip_goal, scan; tolerance=0.05, mode="auto")
        @test automatic.applied
        @test automatic.removed == [1, 2]
        @test automatic.total_relative_bound < 0.05
        # 문턱이 아주 작으면 지우지 않는다. 보호된 특징은 언제나 남긴다.
        log = NuriCore.DecisionLog()
        strict = plan_solid_defeaturing!(log, beam_problem_for, tip_goal, scan; tolerance=1e-6, mode="auto")
        @test isempty(strict.removed)
        protected_scan = detect_features(defeaturing_beam; feature_radius_m=0.008,
                                         protected=[ProtectedRegion("tab", Box((0.15, 0.06, 0.025), (0.01, 0.01, 0.01)))],
                                         protection_margin_m=0.001)
        log = NuriCore.DecisionLog()
        guarded = plan_solid_defeaturing!(log, beam_problem_for, tip_goal, protected_scan; tolerance=0.05, mode="auto")
        protected_ids = [feature.id for feature in protected_scan.features if feature.protected]
        @test length(protected_ids) == 1
        @test protected_ids[1] in guarded.kept
        @test_throws ArgumentError plan_solid_defeaturing!(log, beam_problem_for, tip_goal, scan; mode="maybe")
        # 하중 면에 닿는 특징은 자유면 가정이 틀리므로 믿을 수 없음: 구멍이 나오는 옆면 (y = 0.05)에 압력을 준다.
        hole_feature = only(filter(feature -> feature.kind == :cavity, scan.features))
        side_problem = let mesh = solid_mesh(defeature(scan, [hole_feature.id]), 0.0125; origin=beam_origin)
            support = FixedSupport(face_quadrature(mesh, FaceSelector(1, 0.0)), [1, 2, 3], (0.0, 0.0, 0.0))
            side = FaceSelector(2, 0.05; region=BoundingBox((0.14, 0.04, 0.0), (0.18, 0.06, 0.05)))
            load = surface_load_from_pressure(face_quadrature(mesh, side), 1e5)
            SolidProblem(mesh, LinearElastic(200e9, 0.3); supports=[support], loads=[load])
        end
        side_solution, side_factorization = solve_linear(side_problem)
        side_evaluation = evaluate_solid_goal(tip_goal, side_solution, side_factorization)
        side_impact = solid_feature_impact(side_problem, defeaturing_beam, side_solution, side_evaluation, scan,
                                           hole_feature)
        @test !side_impact.reliable
        @test occursin("고정·하중 면", side_impact.reason)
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
            @test result.defeaturing === nothing

            # 목표와 defeaturing: 끝 근처 탭과 구멍을 영향 기준으로 지운다 (고정·하중 면과 목표 영역은 보호).
            defeaturing_path = joinpath(directory, "defeaturing.toml")
            write(defeaturing_path, """
                [case]
                name = "defeaturing"
                solver = "solid3d_static"
                [[geometry.shapes]]
                type = "box"
                center = [0.1, 0.025, 0.025]
                size = [0.2, 0.05, 0.05]
                [[geometry.shapes]]
                type = "box"
                center = [0.15, 0.0575, 0.025]
                size = [0.006, 0.015, 0.006]
                [[geometry.shapes]]
                type = "cylinder"
                center = [0.16, 0.025, 0.025]
                axis = [0.0, 1.0, 0.0]
                radius = 0.004
                length = 0.1
                operation = "difference"
                [material]
                youngs_modulus = 200e9
                poisson_ratio = 0.3
                [mesh]
                element_size = 0.0125
                [[fixed]]
                face = "x_min"
                [[load]]
                face = "x_max"
                force = [0.0, 0.0, -1000.0]
                [goal]
                type = "displacement"
                direction = [0.0, 0.0, 1.0]
                name = "tip"
                region = { type = "box", center = [0.195, 0.025, 0.025], size = [0.01, 0.05, 0.05] }
                [defeaturing]
                mode = "auto"
                feature_radius = 0.008
                tolerance = 0.05
                [analysis]
                geometric_nonlinearity = "off"
                buckling_check = "off"
                """)
            case = load_case(defeaturing_path)
            result = run_case(case)
            @test result.defeaturing isa SolidDefeaturingPlan
            @test result.defeaturing.applied
            @test result.defeaturing.removed == [1, 2]
            @test result.solution.problem.mesh.shape === result.defeaturing.shape
            summary = result_summary(case, result)
            @test occursin("Defeaturing: removed [1, 2]", summary)
            @test occursin("feature.1.impact", summary)
            @test_throws ArgumentError solid_goal_from_table(Dict("type" => "torque", "region" => Dict("type" => "box",
                "center" => [0.0, 0.0, 0.0], "size" => [1.0, 1.0, 1.0])))
        end
    end
end

include("cad_face_test.jl")
include("stress_refinement_test.jl")
include("solve_cost_test.jl")
include("modal_test.jl")
include("rotating_modes_test.jl")
include("harmonic_test.jl")
include("random_test.jl")
include("contact_test.jl")
include("assembly_test.jl")
include("bolt_test.jl")
include("small_fillet_contact_test.jl")
include("moving_contact_test.jl")
include("loaded_harmonic_test.jl")
include("body_load_test.jl")
include("heat_case_test.jl")
include("plasticity_test.jl")
include("plastic_contact_test.jl")
include("section_forces_test.jl")
