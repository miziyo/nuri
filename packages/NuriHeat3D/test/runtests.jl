# NuriHeat3D 단위 테스트: 선형 풀이기, 잘린 칸 적분, Q1 공간, 패치 시험, 비정상, 목표·세분화 도구, 케이스 실행.
using LinearAlgebra
using NuriCore
using NuriGeometry
using NuriHeat3D
using SparseArrays
using TOML
using Test

@testset "NuriHeat3D" begin
    @testset "선형 풀이기 (IC(0) + PCG)" begin
        # 1D 라플라스 행렬 tridiag(−1, 2, −1): 해 x = 1..N을 되찾는다.
        N = 50
        matrix = spdiagm(-1 => fill(-1.0, N - 1), 0 => fill(2.0, N), 1 => fill(-1.0, N - 1))
        exact = collect(1.0:N)
        x, stats = solve_spd(matrix, matrix * exact)
        @test norm(x - exact) / norm(exact) <= 1e-8
        @test stats.iterations <= N
        @test_throws ArgumentError solve_spd(matrix, ones(N - 1))
    end

    @testset "잘린 칸 적분" begin
        # 상자가 칸에 걸침: 부피와 겉넓이가 정확해야 한다 (평면 원자 단위 잘라내기).
        box = Box((0.013, -0.007, 0.004), (0.3, 0.2, 0.1))
        region = ImplicitRegion(box)
        h = 0.0625
        volume = 0.0
        area = 0.0
        for i in -4:3
            for j in -3:2
                for k in -2:1
                    quadrature = NuriHeat3D.element_quadrature(region, (i * h, j * h, k * h), h)
                    volume += volume_measure(quadrature)
                    area += surface_measure(quadrature)
                end
            end
        end
        @test volume ≈ 0.3 * 0.2 * 0.1 rtol = 1e-12
        @test area ≈ 2 * (0.3 * 0.2 + 0.3 * 0.1 + 0.2 * 0.1) rtol = 1e-12
        # 형상 밖 칸은 빈 적분.
        @test volume_measure(NuriHeat3D.element_quadrature(region, (1.0, 1.0, 1.0), h)) == 0.0
    end

    @testset "Q1 형상 함수" begin
        values = q1_shape_values((0.3, 0.6, 0.2))
        @test sum(values) ≈ 1.0
        gradients = q1_shape_gradients((0.3, 0.6, 0.2), 1.0)
        @test all(abs(sum(gradient[axis] for gradient in gradients)) <= 1e-14 for axis in 1:3)
    end

    @testset "패치 시험 (선형 해, 구멍 Dirichlet + 면 열유속)" begin
        k = 3.0
        exact(x) = 1 + 2 * x[1] - 3 * x[2] + 0.5 * x[3]
        box = Box((0.0123, 0.0071, -0.0042), (1.0, 0.6, 0.4))
        hole = Cylinder((0.21, -0.05, 0.0), (0.0, 0.0, 1.0), 0.09, 1.0)
        shape = ShapeDifference(box, hole)
        conditions = ThermalBoundaryCondition[TemperatureBC(RegionSelector(Cylinder((0.21, -0.05, 0.0), (0.0, 0.0, 1.0), 0.0901, 1.0)),
                                                            (x, t) -> exact(x))]
        gradient = (2.0, -3.0, 0.5)
        half = (0.5, 0.3, 0.2)
        for axis in 1:3
            for side in (-1.0, 1.0)
                center = ntuple(index -> index == axis ? box.center[index] + side * half[index] : box.center[index], 3)
                size = ntuple(index -> index == axis ? 1e-9 : 4.0, 3)
                push!(conditions, HeatFluxBC(RegionSelector(Box(center, size)), k * side * gradient[axis]))
            end
        end
        problem = HeatProblem3D(shape; conductivity_W_mK=k, boundary_conditions=conditions)
        tree = heat_octree(shape; root_size_m=0.25, interior_level=1, surface_level=2, max_level=2)
        space = Q1Space(problem, tree)
        solution = solve_steady(problem, space)
        @test space.hanging_count > 0
        # 매달린 절점의 비적합 면 때문에 기계 정밀도까지는 맞지 않는다 (굵은 격자에서 약 1e-7).
        @test l2_error(space, solution.temperature_K, exact) <= 1e-6
        value, field_gradient = evaluate_field(space, solution.temperature_K, (0.3, 0.1, 0.05))
        @test value ≈ exact((0.3, 0.1, 0.05)) atol = 1e-6
        @test all(isapprox(field_gradient[axis], gradient[axis]; atol=1e-5) for axis in 1:3)
        @test evaluate_field(space, solution.temperature_K, (5.0, 0.0, 0.0)) === nothing
    end

    @testset "정상 상태로 가는 비정상 해" begin
        # 상자, 양 끝 면 온도 고정 (300 K, 400 K): 긴 시간 뒤 선형 정상 해.
        box = Box((0.0, 0.0, 0.0), (1.0, 0.25, 0.25))
        conditions = [TemperatureBC(RegionSelector(Box((-0.5, 0.0, 0.0), (1e-9, 1.0, 1.0))), 300.0),
                      TemperatureBC(RegionSelector(Box((0.5, 0.0, 0.0), (1e-9, 1.0, 1.0))), 400.0)]
        problem = HeatProblem3D(box; conductivity_W_mK=1.0, density_heat_capacity_J_m3K=1.0,
                                boundary_conditions=conditions, initial_temperature_K=350.0)
        space = Q1Space(problem, uniform_heat_octree(box, 2; root_size_m=0.25))
        result = solve_transient(problem, space; end_time_s=4.0, time_step_s=0.1, save_every=10)
        @test length(result.times_s) == 5
        @test l2_error(space, result.temperatures_K[end], x -> 350.0 + 100.0 * x[1]) <= 1e-3
        @test_throws ArgumentError solve_transient(problem, space; end_time_s=1.0, time_step_s=0.3)
        steady_problem = HeatProblem3D(box; conductivity_W_mK=1.0, boundary_conditions=conditions)
        @test_throws ArgumentError solve_transient(steady_problem, space; end_time_s=1.0, time_step_s=0.1)
        @test_throws ArgumentError HeatProblem3D(box; conductivity_W_mK=0.0)
        @test reference_temperature(problem) == 300.0
    end

    @testset "목표·세분화 도구" begin
        @test dorfler_marking([4.0, 1.0, 3.0, 2.0]; fraction=0.5) == [1, 3]
        @test isnan(conservative_goal_error([NaN, 0.1, 0.05]))
        @test conservative_goal_error([NaN, 0.4, 0.1, 0.05, 0.02]) ≈ 0.2
        # 막대 0..1, x = −0.5에 300 K, x = 0.5에 열유속 100 W/m², k = 1 → T = 300 + 100 (x + 0.5).
        box = Box((0.0, 0.0, 0.0), (1.0, 0.25, 0.25))
        problem = HeatProblem3D(box; conductivity_W_mK=1.0, boundary_conditions=[
            TemperatureBC(RegionSelector(Box((-0.5, 0.0, 0.0), (1e-9, 1.0, 1.0))), 300.0),
            HeatFluxBC(RegionSelector(Box((0.5, 0.0, 0.0), (1e-9, 1.0, 1.0))), 100.0)])
        goal = RegionAverageTemperature(Box((0.25, 0.0, 0.0), (0.5, 0.25, 0.25)); name="right half")
        space = Q1Space(problem, uniform_heat_octree(box, 2; root_size_m=0.25))
        evaluation = evaluate_goal(goal, solve_steady(problem, space))
        @test evaluation.value_K ≈ 375.0 rtol = 1e-7
        @test goal_rise(evaluation) ≈ 75.0 rtol = 1e-7
        # 쌍대 해: J(T) = wᵀT 이고 K z = w → J = zᵀF.
        operator = assemble_operator(problem, space)
        load = assemble_load(operator, 0.0)
        @test dot(evaluation.dual_free, load) ≈ evaluation.value_K rtol = 1e-8
    end

    @testset "defeaturing 영향 추정 (작은 구멍)" begin
        # 막대에 작은 단열 구멍: 열유속 방향에 놓인 구멍은 목표를 바꾸지만 작다. 추정과 상한을 검사한다.
        bar = Box((0.0, 0.0, 0.0), (0.2, 0.05, 0.02))
        hole = Cylinder((0.03, 0.0, 0.0), (0.0, 0.0, 1.0), 0.003, 0.1)
        shape = ShapeDifference(bar, hole)
        problem = HeatProblem3D(shape; conductivity_W_mK=50.0, boundary_conditions=[
            TemperatureBC(RegionSelector(Box((-0.1, 0.0, 0.0), (1e-9, 1.0, 1.0))), 300.0),
            HeatFluxBC(RegionSelector(Box((0.1, 0.0, 0.0), (1e-9, 1.0, 1.0))), 1e4)])
        goal = RegionAverageTemperature(Box((0.09, 0.0, 0.0), (0.02, 0.05, 0.02)); name="end")
        scan = detect_features(shape; feature_radius_m=0.005)
        @test length(scan.features) == 1
        mesh = s -> heat_octree(s; root_size_m=0.025, interior_level=2, surface_level=3, max_level=3)
        log = DecisionLog()
        plan = plan_defeaturing_by_impact!(log, problem, goal, scan; mesh=mesh, tolerance=0.05, mode="auto")
        impact = plan.impacts[1]
        @test impact.reliable
        @test impact.kind == :cavity
        @test impact.relative_bound >= abs(impact.relative_estimate)
        # 실제 영향 (같은 옥트리에서 원래 형상과 지운 형상의 목표값 차이)이 상한 안에 있어야 한다.
        tree = mesh(shape)
        reference = reference_temperature(problem)
        full = evaluate_goal(goal, solve_steady(problem, Q1Space(problem, tree)))
        defeatured_problem = with_shape(problem, defeature(scan, [1]))
        defeatured = evaluate_goal(goal, solve_steady(defeatured_problem, Q1Space(defeatured_problem, tree)); reference_K=reference)
        actual = (full.value_K - defeatured.value_K) / (defeatured.value_K - reference)
        @test abs(actual) <= impact.relative_bound
        @test sign(actual) == sign(impact.estimate_K)
        @test any(decision -> decision.name == "feature.1.impact", log)
        off_plan = plan_defeaturing_by_impact!(DecisionLog(), problem, goal, scan; mesh=mesh, mode="off")
        @test isempty(off_plan.removed)
        @test_throws ArgumentError plan_defeaturing_by_impact!(DecisionLog(), problem, goal, scan; mesh=mesh, tolerance=0.0)
    end

    @testset "돌고 도는 절점 묶음이 생기는 형상 (OpenFOAM flange)" begin
        # 걸린 절점과 작은 조각 칸의 절점이 서로 기대어 풀이가 멈췄던 형상과 격자다.
        root = normpath(joinpath(@__DIR__, "..", "..", ".."))
        params = TOML.parsefile(joinpath(root, "examples", "openfoam_tutorials", "flange.toml"))
        params["geometry"]["stl"] = joinpath(root, params["geometry"]["stl"])
        merge!(params["mesh"], Dict("surface_level" => 2, "interior_level" => 2))
        result = run_heat3d_case(params)
        @test all(sum(result.space.constraint; dims=2) .≈ 1)
        # 몸 안의 온도는 준 온도 (273 K와 573 K) 사이다. 온도를 준 면의 가장자리에서만 몇 K 벗어난다. 몸 밖의 절점 값은 뜻이 없다.
        inside = Float64[]
        for element in eachindex(result.space.elements)
            nodal = NuriHeat3D.element_values(result.space, result.temperature_K, element)
            append!(inside, (sum(q1_shape_values(xi) .* nodal) for xi in result.space.quadratures[element].volume_points))
        end
        @test 263 < minimum(inside)
        @test maximum(inside) < 583
    end

    @testset "케이스 실행 (정상, 자동 설정)" begin
        params = Dict{String, Any}(
            "geometry" => Dict{String, Any}("shapes" => Any[
                Dict{String, Any}("type" => "box", "center" => [0.0, 0.0, 0.0], "size" => [0.2, 0.05, 0.05])]),
            "material" => Dict{String, Any}("conductivity" => 10.0),
            "boundary" => Any[
                Dict{String, Any}("kind" => "temperature", "temperature" => 300.0,
                                  "region" => Dict{String, Any}("type" => "box", "center" => [-0.1, 0.0, 0.0], "size" => [1e-9, 1.0, 1.0])),
                Dict{String, Any}("kind" => "heat_flux", "flux" => 1000.0,
                                  "region" => Dict{String, Any}("type" => "box", "center" => [0.1, 0.0, 0.0], "size" => [1e-9, 1.0, 1.0]))],
            "probe" => Any[Dict{String, Any}("name" => "middle", "point" => [0.0, 0.0, 0.0])],
            "defeaturing" => Dict{String, Any}("mode" => "off"),
        )
        result = run_heat3d_case(params)
        # T(x) = 300 + q (x + 0.1) / k → 가운데 310 K.
        @test result.probe_values_K[1] ≈ 310.0 rtol = 1e-7
        decisions = Dict(decision.name => decision for decision in result.decisions)
        @test decisions["mesh.root_cells"].mode == :auto
        @test !decisions["mesh.goal_refinement"].value
        @test occursin("Probe middle", heat3d_summary(result))
        params["probe"] = Any[Dict{String, Any}("name" => "outside", "point" => [1.0, 0.0, 0.0])]
        @test_throws ArgumentError run_heat3d_case(params)
        params["boundary"][1]["kind"] = "radiation"
        @test_throws ArgumentError run_heat3d_case(params)
        @test "heat3d_steady" in available_solvers()
        @test "heat3d_transient" in available_solvers()
    end
end

include("mesh_region_test.jl")
include("cad_face_test.jl")
include("surface_exchange_test.jl")
include("temperature_check_test.jl")
include("time_stepping_test.jl")
include("time_values_test.jl")
include("radiation_test.jl")
include("cavity_radiation_test.jl")

@testset "온전한 칸의 요소 행렬" begin
    # 변 h, 전도도 k인 칸: K = k h K₁, M = ρc h³ M₁. 적분점에서 바로 더한 값과 같아야 한다.
    h, k, rho_c = 0.02, 45.0, 3.6e6
    stiffness, mass = zeros(8, 8), zeros(8, 8)
    cube = NuriHeat3D.element_quadrature(Box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0)), (0.0, 0.0, 0.0), h)
    NuriHeat3D.add_volume_matrices!(stiffness, mass, cube, h, k, rho_c)
    unit_stiffness, unit_mass = NuriHeat3D.unit_cube_matrices()
    @test stiffness ≈ k * h * unit_stiffness rtol=1e-13
    @test mass ≈ rho_c * h^3 * unit_mass rtol=1e-13
    # 해석해: K₁의 대각 1/3, 질량의 합 1
    @test unit_stiffness[1, 1] ≈ 1 / 3 rtol=1e-13
    @test sum(unit_mass) ≈ 1 rtol=1e-13
end
include("heat_assembly_test.jl")
