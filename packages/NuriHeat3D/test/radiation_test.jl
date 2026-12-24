# 복사 경계 조건: 막대의 정확한 해, 식는 덩어리, 격자 수렴, 열의 합, 쌍대 해, 케이스 파일.

# f(T) = 0의 해를 반으로 나눠 찾는다. f는 줄어드는 함수다.
function falling_root(f, low, high)
    for step in 1:200
        middle = (low + high) / 2
        low, high = f(middle) > 0 ? (middle, high) : (low, middle)
    end
    return (low + high) / 2
end

@testset "복사 경계 조건" begin
    sigma = STEFAN_BOLTZMANN
    whole = AllBoundary()
    face(axis, value) = PredicateSelector(x -> abs(x[axis] - value) < 1e-9)
    rod = Box((0.05, 0.01, 0.01), (0.1, 0.02, 0.02))
    rod_tree = uniform_heat_octree(rod, 0; root_size_m=0.005)

    @testset "한 끝이 뜨겁고 다른 끝이 복사하는 막대: k (T₀ − T) / L = εσ (T⁴ − T_∞⁴) + h (T − T_∞)" begin
        k, emissivity = 55.6, 0.98
        for h in (0.0, 80.0)
            tip_K = falling_root(T -> k * (1000 - T) / 0.1 - emissivity * sigma * (T^4 - 300.0^4) - h * (T - 300), 300.0, 1000.0)
            problem = HeatProblem3D(rod; conductivity_W_mK=k, boundary_conditions=[TemperatureBC(face(1, 0.0), 1000.0),
                                                                                  RadiationBC(face(1, 0.1), emissivity, 300.0; coefficient_W_m2K=h)])
            solution = solve_steady(problem, Q1Space(problem, rod_tree))
            space = solution.operator.space
            @test evaluate_field(space, solution.temperature_K, (0.1 - 1e-9, 0.01, 0.01))[1] ≈ tip_K rtol = 1e-6
            @test evaluate_field(space, solution.temperature_K, (0.05, 0.004, 0.013))[1] ≈ (1000 + tip_K) / 2 rtol = 1e-7
            heat, _ = boundary_heat(solution)
            @test heat[1] ≈ k * (1000 - tip_K) / 0.1 * 0.02^2 rtol = 1e-6
            @test sum(heat) ≈ 0 atol = 1e-6 * heat[1]
        end
        @test reference_temperature(HeatProblem3D(rod; conductivity_W_mK=1.0, boundary_conditions=[RadiationBC(whole, 0.5, 250.0)])) == 250.0
    end

    @testset "열원만 있고 복사로만 식는 덩어리: 표면의 평균 T⁴ = T_∞⁴ + Q V / (εσ A)" begin
        cube = Box((0.0, 0.0, 0.0), (0.02, 0.02, 0.02))
        problem = HeatProblem3D(cube; conductivity_W_mK=1e6, source_W_m3=2e6, boundary_conditions=[RadiationBC(whole, 0.7, 290.0)])
        solution = solve_steady(problem, Q1Space(problem, uniform_heat_octree(cube, 0; root_size_m=0.005)))
        @test solution.temperature_K[1] ≈ (290.0^4 + 2e6 * 0.02 / 6 / (0.7 * sigma))^0.25 rtol = 1e-5
    end

    @testset "식는 덩어리: T⁻³ = T₀⁻³ + 3εσA t / (ρcV), 시간 간격의 2차" begin
        cube = Box((0.0, 0.0, 0.0), (0.02, 0.02, 0.02))
        problem = HeatProblem3D(cube; conductivity_W_mK=1e6, density_heat_capacity_J_m3K=3.6e6, initial_temperature_K=1200.0,
                                boundary_conditions=[RadiationBC(whole, 0.8, 0.0)])
        space = Q1Space(problem, uniform_heat_octree(cube, 0; root_size_m=0.01))
        exact_K = (1200.0^-3 + 3 * 0.8 * sigma * 6 / 0.02 * 400 / 3.6e6)^(-1 / 3)
        errors = [abs(solve_transient(problem, space; end_time_s=400.0, time_step_s=400.0 / steps).temperatures_K[end][1] - exact_K) for steps in (160, 320, 640)]
        @test errors[3] < 1e-4 * exact_K
        @test all(>(1.7), observed_orders([4.0, 2.0, 1.0], errors))
    end

    @testset "주위 온도가 시간의 표를 따르면 멈춘 값으로 푼 해와 같다" begin
        cube = Box((0.0, 0.0, 0.0), (0.02, 0.02, 0.02))
        signal = NuriCore.signal_from_table(Dict("type" => "table", "times" => [0.0, 10.0], "values" => [600.0, 600.0]), "ambient"; values_key="values", jumps=true)
        temperatures = map((600.0, NuriHeat3D.TimedValue(1.0, signal))) do ambient
            problem = HeatProblem3D(cube; conductivity_W_mK=50.0, density_heat_capacity_J_m3K=3.6e6, initial_temperature_K=300.0,
                                    boundary_conditions=[RadiationBC(whole, 0.8, ambient; coefficient_W_m2K=20.0)])
            solve_transient(problem, Q1Space(problem, uniform_heat_octree(cube, 0; root_size_m=0.01)); end_time_s=10.0, time_step_s=1.0).temperatures_K[end]
        end
        @test temperatures[1] ≈ temperatures[2] rtol = 1e-9
        @test all(>(300.0), temperatures[1])
    end

    @testset "공 (잘린 칸), 만든 해 T = 700 + 200 (x² − y²) / R: 격자 3개, 2차" begin
        R, k = 0.05, 2.0
        ball = Sphere((0.0, 0.0, 0.0), R)
        exact(x) = 700 + 200 * (x[1]^2 - x[2]^2) / R
        # T_∞⁴ = T⁴ + k ∂T/∂n / (εσ). 적분점은 표면에서 조금 떨어져 있으므로 법선은 x/|x|를 쓴다.
        function ambient(x, t)
            slope = 400 * (x[1]^2 - x[2]^2) / R / sqrt(sum(abs2, x))
            return (exact(x)^4 + k * slope / (0.9 * sigma))^0.25
        end
        problem = HeatProblem3D(ball; conductivity_W_mK=k, boundary_conditions=[RadiationBC(whole, 0.9, ambient)])
        sizes = [0.02, 0.01, 0.005]
        errors = map(sizes) do h
            solution = solve_steady(problem, Q1Space(problem, uniform_heat_octree(ball, 0; root_size_m=h)))
            l2_error(solution.operator.space, solution.temperature_K, exact)
        end
        @test all(>(1.7), observed_orders(sizes, errors))
    end

    @testset "쌍대 해는 푼 온도에서의 기울기다, 선형으로 바꾼 문제의 해가 같다" begin
        solve(source) = begin
            problem = HeatProblem3D(rod; conductivity_W_mK=10.0, source_W_m3=source, boundary_conditions=[RadiationBC(whole, 0.6, 300.0)])
            solve_steady(problem, Q1Space(problem, rod_tree); tolerance=1e-13)
        end
        goal = RegionAverageTemperature(Box((0.05, 0.01, 0.01), (0.02, 0.02, 0.02)))
        evaluation = evaluate_goal(goal, solve(1e6))
        shifted = [evaluate_goal(goal, solve(source)).value_K for source in (0.999e6, 1.001e6)]
        operator = solve(1e6).operator
        source_load = assemble_load(HeatOperator(HeatProblem3D(rod; conductivity_W_mK=10.0, source_W_m3=1.0), operator.space, operator.stiffness, operator.mass,
                                                 operator.nitsche_penalty, [zeros(Int, length(list)) for list in operator.surface_conditions]), 0.0)
        @test (shifted[2] - shifted[1]) / 2e3 ≈ sum(evaluation.dual_free .* source_load) rtol = 1e-5
        solution = solve(1e6)
        linear = NuriHeat3D.with_linear_radiation(solution.operator.problem, solution.operator.space, solution.temperature_K, 0.001)
        @test !any(condition -> condition isa RadiationBC, linear.boundary_conditions)
        @test solve_steady(linear, solution.operator.space).temperature_K ≈ solution.temperature_K rtol = 1e-6
    end

    @testset "케이스 표와 틀린 값" begin
        entry = Dict{String, Any}("kind" => "radiation", "emissivity" => 0.9, "ambient" => 300.0)
        condition = boundary_condition_from_table(entry)
        @test condition isa RadiationBC && condition.emissivity == 0.9 && condition.coefficient_W_m2K == 0
        @test boundary_condition_from_table(merge(entry, Dict("h" => 12.0))).coefficient_W_m2K == 12.0
        @test_throws ArgumentError boundary_condition_from_table(merge(entry, Dict("emissivity" => 1.2)))
        @test_throws ArgumentError boundary_condition_from_table(merge(entry, Dict("ambient" => -20.0)))
        @test_throws ArgumentError boundary_condition_from_table(Dict{String, Any}("kind" => "radiation", "ambient" => 300.0))
        problem = HeatProblem3D(rod; conductivity_W_mK=1.0, boundary_conditions=[condition])
        @test_throws ArgumentError SurfaceExchange(problem, Q1Space(problem, rod_tree), [[(0.1, 0.01, 0.01)]], [1e-4], 10.0)
    end
end
