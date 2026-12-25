# 작업 116: 시간과 메모리를 줄인 계산이 줄이기 전의 정의와 같은 값을 주는지 본다.

using LinearAlgebra, SparseArrays, Test
using NuriGeometry, NuriSolid3D

# 구멍 난 판: 안 요소, 잘린 요소, 걸린 절점이 모두 있다.
function holed_plate_problem(mesh=nothing; previous=nothing)
    shape = ShapeDifference(Box((0.05, 0.02, 0.005), (0.1, 0.04, 0.01)), Cylinder((0.05, 0.02, 0.005), (0.0, 0.0, 1.0), 0.008, 0.02))
    if mesh === nothing
        mesh = solid_mesh(shape, 0.01; origin=(0.0, 0.0, 0.0))
    end
    support = FixedSupport(face_quadrature(mesh, FaceSelector(1, 0.0)), [1, 2, 3], (0.0, 0.0, 0.0))
    load = surface_load_from_force(face_quadrature(mesh, FaceSelector(1, 0.1)), (1000.0, 0.0, 0.0))
    return SolidProblem(mesh, LinearElastic(200e9, 0.3); supports=[support], loads=[load], previous=previous)
end

@testset "풀이 비용 줄이기" begin
    coarse = holed_plate_problem()
    marked = [element for element in coarse.mesh.active_elements if coarse.mesh.state[element] == :cut][1:2]
    fine_mesh = refine_elements(coarse.mesh, marked)
    fresh = holed_plate_problem(fine_mesh)

    @testset "나누기 전의 적분점 다시 쓰기" begin
        reused = holed_plate_problem(fine_mesh; previous=coarse)
        @test length(reused.rules) == length(fresh.rules)
        for (rule, expected) in zip(reused.rules, fresh.rules)
            @test rule.weights_m3 == expected.weights_m3
            @test rule.is_physical == expected.is_physical
            @test rule.shape_gradients == expected.shape_gradients
        end
        # 바뀌지 않은 잘린 요소는 새로 만들지 않고 같은 것을 쓴다.
        @test any(rule -> any(old -> old === rule, coarse.rules), reused.rules)
    end

    @testset "강성 행렬 모으기" begin
        @test !isempty(fine_mesh.hanging_nodes)
        displacement = 1e-5 .* sin.(1:dof_count(fresh))
        for nonlinear in (false, true)
            stiffness, internal_force = assemble_system(fresh, displacement, nonlinear)
            expected = Matrix(fresh.penalty_stiffness)
            expected_force = fresh.penalty_stiffness * displacement .- fresh.penalty_force
            for (rule, dofs) in zip(fresh.rules, fresh.element_dofs)
                element_displacement = NuriSolid3D.element_displacement_matrix(displacement, dofs)
                force, tangent = element_force_and_tangent(fresh.material, rule, element_displacement, nonlinear)
                expected[dofs, dofs] .+= tangent
                expected_force[dofs] .+= force
            end
            @test norm(stiffness - expected) <= 1e-12 * norm(expected)
            @test internal_force ≈ expected_force rtol = 1e-10
            # 걸린 절점을 없앤 행렬을 바로 만든 것과 Tᵀ K T가 같다.
            free_map = NuriSolid3D.free_dof_map(fresh)
            reduced, reduced_force = NuriSolid3D.assemble_reduced(fresh, displacement, nonlinear, free_map)
            @test norm(reduced - transpose(free_map) * expected * free_map) <= 1e-12 * norm(expected)
            @test reduced_force ≈ expected_force rtol = 1e-10
            @test all(size -> size % 3 == 0, diff(NuriSolid3D.column_groups(reduced)))
            # 앞서 만든 행렬의 자리에 새 값을 적어도 같다.
            old_matrix, _ = NuriSolid3D.assemble_reduced(fresh, 3 .* displacement, true, free_map)
            rewritten, _ = NuriSolid3D.assemble_reduced(fresh, displacement, nonlinear, free_map; old_matrix=old_matrix)
            @test rewritten === old_matrix
            @test rewritten == reduced
        end
    end

    @testset "이미 구한 선형 해 쓰기" begin
        linear_solution, _ = solve_linear(fresh)
        result = solve_static(fresh; buckling_check="off", linear_solution=linear_solution)
        @test result.linear_solution === linear_solution
        @test result.solution.u == solve_static(fresh; buckling_check="off").solution.u
        @test_throws ArgumentError solve_static(coarse; linear_solution=linear_solution)
    end

    # 표시 1 (앞쪽), 2 (띠), 3 (뒤쪽)인 그래프에서 띠의 꼭짓점을 빼면 앞쪽과 뒤쪽이 끊기는가
    function separates(neighbors, side, removed)
        reached = side .== 1
        queue = findall(reached)
        while !isempty(queue)
            for other in neighbors[pop!(queue)]
                if !reached[other] && other ∉ removed
                    reached[other] = true
                    push!(queue, other)
                end
            end
        end
        return !any(reached .& (side .== 3))
    end

    @testset "가장 작은 분리 집합" begin
        # 정해진 규칙으로 만든 작은 그래프에서 띠의 부분집합을 모두 세어 비교한다.
        band = 3:10
        side = [1, 1, fill(2, 8)..., 3, 3]
        sizes_seen = Set{Int}()
        for seed in 1:60
            neighbors = [Int[] for _ in side]
            for a in 1:11, b in (a + 1):12
                touches = side[a] == 1 && side[b] == 3
                if !touches && mod(seed * (7a + 13b + a * b * seed), 11) < 3
                    push!(neighbors[a], b)
                    push!(neighbors[b], a)
                end
            end
            separator, reached = NuriSolid3D.smallest_separator(neighbors, side, band, 1:2, NuriSolid3D.DissectionWorkspace(12))
            smallest = minimum(count_ones(mask) for mask in 0:255
                               if separates(neighbors, side, [band[k] for k in 1:8 if (mask >> (k - 1)) & 1 == 1]))
            @test length(separator) == smallest
            @test separates(neighbors, side, separator)
            @test isdisjoint(separator, reached)
            push!(sizes_seen, smallest)
        end
        @test length(sizes_seen) >= 4
    end

    @testset "좁은 목에서 나누기" begin
        # 6 × 6 × 6 격자 덩어리 둘을 꼭짓점 4개짜리 목으로 이으면 뿌리의 분리 집합은 목의 한 단면이다.
        points = [(i, j, k) for i in 1:15 for j in 1:6 for k in 1:6 if i <= 6 || i >= 10 || (j in 3:4 && k in 3:4)]
        number = Dict(point => index for (index, point) in enumerate(points))
        neighbors = [[number[other] for other in (point .+ step for step in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)))
                      if haskey(number, other)] for point in points]
        tree = NuriSolid3D.dissection_tree(neighbors, fill(3, length(points)), 96)
        @test length(tree[end].vertices) == 4
        @test sort(reduce(vcat, node.vertices for node in tree)) == 1:length(points)
    end
end
