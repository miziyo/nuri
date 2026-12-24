# 면끼리 주고받는 복사: 보는 비율의 식, 동심 구의 수렴, 가림막, 열린 공동, 비정상, 케이스 파일.

@testset "면끼리 주고받는 복사" begin
    sigma = STEFAN_BOLTZMANN
    face(axis, value) = PredicateSelector(x -> abs(x[axis] - value) < 1e-9)
    corners_box(low, high) = Box((low .+ high) ./ 2, high .- low)
    even_space(assembly, size_m) = AssemblySpace(assembly, [uniform_heat_octree(problem.shape, 0; root_size_m=size_m) for problem in assembly.problems])

    @testset "보는 비율: 마주 본 두 정사각형 0.199825, 모서리를 맞댄 두 정사각형 0.200044" begin
        shapes = (corners_box((0.0, 0.0, -0.5), (1.0, 1.0, 0.0)), corners_box((0.0, 0.0, 1.0), (1.0, 1.0, 1.5)), corners_box((-0.5, 0.0, 0.0), (0.0, 1.0, 1.0)))
        faces = (face(3, 0.0), face(3, 1.0), face(1, 0.0))
        assembly = HeatAssembly(["floor", "ceiling", "wall"], [HeatProblem3D(shape; conductivity_W_mK=1.0,
            boundary_conditions=[CavityRadiationBC(selector, 1.0; ambient_K=300.0)]) for (shape, selector) in zip(shapes, faces)])
        for size_m in (0.5, 0.25, 0.125)
            cavity = only(NuriHeat3D.radiation_terms(assemble_operator(assembly, even_space(assembly, size_m))).cavities)
            of_part = [findall(patch -> patch.condition[1] == part, cavity.patches) for part in 1:3]
            @test sum(cavity.exchange_m2[of_part[1], of_part[2]]) ≈ 0.199825 atol = 2e-5
            @test sum(cavity.exchange_m2[of_part[1], of_part[3]]) ≈ 0.200044 atol = 2e-5
            @test cavity.exchange_m2 == transpose(cavity.exchange_m2)
        end
    end

    @testset "동심 구: Q = σ A₁ (T₁⁴ − T₂⁴) / (1/ε₁ + A₁/A₂ (1/ε₂ − 1))" begin
        inner_m, outer_m, wall_m, heat_W = 0.05, 0.1, 0.12, 30.0
        on_sphere(radius_m) = PredicateSelector(x -> abs(sqrt(sum(abs2, x)) - radius_m) < 0.004)
        ball = Sphere((0.0, 0.0, 0.0), inner_m)
        shell = ShapeDifference(Sphere((0.0, 0.0, 0.0), wall_m), Sphere((0.0, 0.0, 0.0), outer_m))
        area_m2 = 4 * pi * inner_m^2
        exact_K = (400.0^4 + heat_W / (sigma * area_m2) * (1 / 0.7 + (inner_m / outer_m)^2 * (1 / 0.4 - 1)))^0.25
        assembly = HeatAssembly(["ball", "shell"],
            [HeatProblem3D(ball; conductivity_W_mK=1e4, source_W_m3=heat_W / (4 / 3 * pi * inner_m^3), boundary_conditions=[CavityRadiationBC(AllBoundary(), 0.7)]),
             HeatProblem3D(shell; conductivity_W_mK=1e4, boundary_conditions=[CavityRadiationBC(on_sphere(outer_m), 0.4), TemperatureBC(on_sphere(wall_m), 400.0)])])
        errors_K = map((0.03, 0.02, 0.0133)) do size_m
            space = even_space(assembly, size_m)
            solution = solve_steady(assembly, space)
            conditions_W, source_W = boundary_heat(solution)
            @test conditions_W[1] ≈ -source_W rtol = 1e-6
            @test conditions_W[1] ≈ -conditions_W[2] rtol = 1e-8
            abs(surface_temperatures(space, [solution.temperature_K], (inner_m - 1e-4, 0.0, 0.0))[1] - exact_K)
        end
        @test issorted(errors_K; rev=true)
        @test errors_K[3] < 0.4
    end

    @testset "두 판 사이의 가림막: 온도를 준 곳이 없는 부품도 복사로만 정해진다" begin
        plate(low, high, conditions) = HeatProblem3D(corners_box((0.0, 0.0, low), (0.1, 0.1, high)); conductivity_W_mK=1e4, boundary_conditions=conditions)
        shielded = HeatAssembly(["cold", "shield", "hot"],
            [plate(-0.01, 0.0, [TemperatureBC(face(3, -0.01), 300.0), CavityRadiationBC(face(3, 0.0), 0.8)]),
             plate(0.01, 0.02, [CavityRadiationBC(face(3, 0.01), 0.1), CavityRadiationBC(face(3, 0.02), 0.3)]),
             plate(0.03, 0.04, [TemperatureBC(face(3, 0.04), 900.0), CavityRadiationBC(face(3, 0.03), 0.5)])])
        solution = solve_steady(shielded, even_space(shielded, 0.01))
        heat_W = 0.01 * sigma * (900.0^4 - 300.0^4) / ((1 / 0.8 + 1 / 0.1 - 1) + (1 / 0.3 + 1 / 0.5 - 1))
        # 조건의 차례: 찬 판의 바깥, 안쪽, 가림막의 아래, 위, 뜨거운 판의 바깥, 안쪽
        @test boundary_heat(solution)[1] ≈ heat_W .* [-1, 1, -1, 1, 1, -1] rtol = 1e-3
        cavity = only(solution.radiation.cavities)
        cold, hot = [findall(patch -> patch.condition[1] == part, cavity.patches) for part in (1, 3)]
        @test all(iszero, cavity.exchange_m2[cold, hot])
    end

    @testset "볼록한 물체 하나의 열린 공동은 주위로 나가는 복사와 같다" begin
        cube = Box((0.0, 0.0, 0.0), (0.02, 0.02, 0.02))
        solve(condition) = solve_steady(HeatProblem3D(cube; conductivity_W_mK=20.0, source_W_m3=2e6, boundary_conditions=[condition]),
                                        Q1Space(HeatProblem3D(cube; conductivity_W_mK=20.0), uniform_heat_octree(cube, 0; root_size_m=0.005)))
        open_cavity, plain = solve(CavityRadiationBC(AllBoundary(), 0.7; ambient_K=290.0)), solve(RadiationBC(AllBoundary(), 0.7, 290.0))
        @test open_cavity.temperature_K ≈ plain.temperature_K rtol = 1e-9
        @test boundary_heat(open_cavity)[1] ≈ boundary_heat(plain)[1] rtol = 1e-8
    end

    @testset "비정상: 복사로 데워지는 얇은 판은 dT/dt = εσ (T_h⁴ − T⁴) / (ρcL)를 따른다" begin
        hot = HeatProblem3D(corners_box((0.0, 0.0, -0.01), (0.04, 0.04, 0.0)); conductivity_W_mK=1e5, density_heat_capacity_J_m3K=3.6e6, initial_temperature_K=800.0,
                            boundary_conditions=[TemperatureBC(face(3, -0.01), 800.0), CavityRadiationBC(face(3, 0.0), 1.0)])
        cold = HeatProblem3D(corners_box((0.0, 0.0, 0.01), (0.04, 0.04, 0.02)); conductivity_W_mK=1e5, density_heat_capacity_J_m3K=3.6e6, initial_temperature_K=300.0,
                             boundary_conditions=[CavityRadiationBC(face(3, 0.01), 0.5)])
        assembly = HeatAssembly(["hot", "cold"], [hot, cold])
        space = even_space(assembly, 0.01)
        # 간격 1 s의 2차 룽게·쿠타로 만든 기준
        rate(T) = 0.5 * sigma * (800.0^4 - T^4) / (3.6e6 * 0.01)
        reference_K = 300.0
        for step in 1:2000
            reference_K += rate(reference_K + 0.5 * rate(reference_K))
        end
        errors = map((50.0, 25.0, 12.5)) do step_s
            result = solve_transient(assembly, space; end_time_s=2000.0, time_step_s=step_s)
            abs(surface_temperatures(space, [result.temperatures_K[end]], (0.02, 0.02, 0.02))[1] - reference_K)
        end
        @test errors[3] < 0.05
        @test issorted(collect(errors); rev=true)
    end

    @testset "잘못된 입력" begin
        entry = Dict{String, Any}("kind" => "cavity_radiation", "emissivity" => 0.9)
        @test boundary_condition_from_table(entry).ambient_K === nothing
        @test boundary_condition_from_table(merge(entry, Dict("cavity" => "a", "ambient" => 290.0))) isa CavityRadiationBC
        @test_throws ArgumentError CavityRadiationBC(AllBoundary(), 1.2)
        @test_throws ArgumentError CavityRadiationBC(AllBoundary(), 0.5; ambient_K=-1.0)
        shape_tables = [Dict{String, Any}("type" => "box", "center" => [0.05, 0.05, 0.05], "size" => [0.1, 0.1, 0.1]),
                        Dict{String, Any}("type" => "box", "center" => [0.05, 0.05, 0.05], "size" => [0.05, 0.05, 0.05], "operation" => "difference")]
        inside = Dict("type" => "box", "center" => [0.05, 0.05, 0.05], "size" => [0.05, 0.05, 0.05])
        case(conditions...; extra...) = merge(Dict{String, Any}("geometry" => Dict("shapes" => shape_tables), "material" => Dict("conductivity" => 10.0),
            "boundary" => collect(conditions)), Dict{String, Any}(string(key) => value for (key, value) in extra))
        # 닫힌 공동만으로는 온도의 높이를 정하지 못한다.
        @test_throws ArgumentError run_heat3d_case(case(merge(entry, Dict("region" => inside))))
        cooled = Dict{String, Any}("kind" => "convection", "h" => 10.0, "ambient" => 300.0)
        goal = Dict("region" => Dict("type" => "box", "center" => [0.05, 0.05, 0.01], "size" => [0.02, 0.02, 0.02]))
        result = run_heat3d_case(case(merge(entry, Dict("region" => inside)), cooled; goal=goal, source=Dict("volumetric" => 1e4)))
        @test isempty(result.adaptive_steps)
        @test boundary_heat(result.steady)[1][1] ≈ 0 atol = 1e-6
        @test_throws ArgumentError run_heat3d_case(case(merge(entry, Dict("region" => inside)), cooled; goal=goal, mesh=Dict("goal_refinement" => true)))
        # 서로 보지 못하는 바깥 면은 닫힌 공동이 아니다. 주위 온도는 모든 면에 주거나 아무 면에도 주지 않는다.
        @test_throws ArgumentError run_heat3d_case(case(Dict{String, Any}("kind" => "temperature", "temperature" => 300.0, "region" => inside), entry))
        half = Dict("type" => "box", "center" => [0.05, 0.05, 0.025], "size" => [0.05, 0.05, 0.0001])
        @test_throws ArgumentError run_heat3d_case(case(merge(entry, Dict("region" => half, "ambient" => 300.0)), merge(entry, Dict("region" => inside)), cooled))
    end
end
