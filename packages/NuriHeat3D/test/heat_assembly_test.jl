# 재료가 다른 부품을 이은 열전도: 맞닿은 넓이, 직렬 열저항, 동심 원통의 수렴, 비정상, 복사, 케이스 파일.

@testset "재료가 다른 부품의 열전도" begin
    face(axis, value) = PredicateSelector(x -> abs(x[axis] - value) < 1e-9)
    corners_box(low, high) = Box((low .+ high) ./ 2, high .- low)
    even_space(assembly, sizes_m) = AssemblySpace(assembly, [uniform_heat_octree(problem.shape, 0; root_size_m=size_m) for (problem, size_m) in zip(assembly.problems, sizes_m)])

    @testset "단면이 같은 두 막대: q = ΔT / (L₁/k₁ + r + L₂/k₂)" begin
        left, right = corners_box((0.0, 0.0, 0.0), (0.05, 0.02, 0.02)), corners_box((0.05, 0.0, 0.0), (0.09, 0.02, 0.02))
        hot = HeatProblem3D(left; conductivity_W_mK=398.0, boundary_conditions=[TemperatureBC(face(1, 0.0), 400.0)])
        cold = HeatProblem3D(right; conductivity_W_mK=13.5, boundary_conditions=[TemperatureBC(face(1, 0.09), 300.0)])
        # 칸이 맞으면 정확하다. 맞지 않으면 한 칸 안에서 상대의 기울기가 꺾여 적분 오차가 조금 남는다.
        for resistance in (0.0, 2e-4, 1e-2), (size_m, tolerance) in ((0.01, 1e-7), (0.0077, 1e-5))
            assembly = HeatAssembly(["left", "right"], [hot, cold]; resistances=Dict((1, 2) => resistance))
            space = even_space(assembly, (0.01, size_m))
            solution = solve_steady(assembly, space)
            heat_W = 0.02^2 * 100 / (0.05 / 398 + resistance + 0.04 / 13.5)
            @test only(solution.operator.links).area_m2 ≈ 0.02^2 rtol = 1e-9
            @test only(link_heat(solution)) ≈ heat_W rtol = tolerance
            @test boundary_heat(solution)[1] ≈ [heat_W, -heat_W] rtol = tolerance
            jump_K = heat_W / 0.02^2 * resistance
            sides = [surface_temperature(part, solution.temperature_K[NuriHeat3D.part_nodes(space, number)], (0.05, 0.011, 0.007)) for (number, part) in enumerate(space.parts)]
            @test sides[1] - sides[2] ≈ jump_K atol = 100 * tolerance
        end
        blocked = HeatAssembly(["left", "right"], [hot, cold]; resistances=Dict((1, 2) => Inf))
        solution = solve_steady(blocked, even_space(blocked, (0.01, 0.01)))
        @test only(link_heat(solution)) == 0
        @test collect(extrema(solution.temperature_K)) ≈ [300.0, 400.0] rtol = 1e-8
    end

    @testset "모서리가 어긋난 상자도 맞닿은 넓이가 정확하다" begin
        low, high = corners_box((0.0, 0.0, 0.0), (0.05, 0.02, 0.02)), corners_box((0.05, -0.003, 0.004), (0.09, 0.031, 0.017))
        problems = [HeatProblem3D(shape; conductivity_W_mK=1.0, boundary_conditions=[ConvectionBC(AllBoundary(), 5.0, 300.0)]) for shape in (low, high)]
        assembly = HeatAssembly(["low", "high"], problems)
        for size_m in (0.01, 0.005)
            operator = assemble_operator(assembly, even_space(assembly, (size_m, 0.77 * size_m)))
            @test only(operator.links).area_m2 ≈ 0.02 * 0.013 rtol = 1e-3
            # 맞닿은 자리에는 대류를 주지 않는다: Σ K = h × (남은 넓이).
            free_area_m2 = 4 * 0.05 * 0.02 + 2 * 0.02^2 + 2 * (0.034 * 0.013 + 0.04 * 0.013 + 0.04 * 0.034) - 2 * 0.02 * 0.013
            @test sum(operator.stiffness) ≈ 5.0 * free_area_m2 rtol = 1e-3
        end
        apart = HeatAssembly(["low", "high"], [problems[1], HeatProblem3D(corners_box((0.051, 0.0, 0.0), (0.09, 0.02, 0.02)); conductivity_W_mK=1.0)])
        @test isempty(assemble_operator(apart, even_space(apart, (0.01, 0.01))).links)
        far = HeatAssembly(apart.names, apart.problems; resistances=Dict((1, 2) => 0.1))
        @test_throws ArgumentError assemble_operator(far, even_space(far, (0.01, 0.01)))
        overlapping = HeatAssembly(["low", "high"], [problems[1], HeatProblem3D(corners_box((0.04, 0.0, 0.0), (0.09, 0.02, 0.02)); conductivity_W_mK=1.0)])
        @test_throws "overlap" assemble_operator(overlapping, even_space(overlapping, (0.01, 0.01)))
        @test_throws ArgumentError HeatAssembly(["low"], problems[1:1])
        @test_throws ArgumentError HeatAssembly(["low", "high"], problems; resistances=Dict((2, 1) => 0.0))
    end

    @testset "동심 원통: 굽은 면에서도 오차가 h²로 준다" begin
        inner_m, middle_m, outer_m, height_m = 0.02, 0.04, 0.06, 0.01
        axis = (0.0, 0.0, 1.0)
        tube(small_m, large_m) = ShapeDifference(Cylinder((0.0, 0.0, height_m / 2), axis, large_m, height_m), Cylinder((0.0, 0.0, height_m / 2), axis, small_m, 2 * height_m))
        side(radius_m) = PredicateSelector(x -> abs(hypot(x[1], x[2]) - radius_m) < 0.1 * radius_m && 1e-9 < x[3] < height_m - 1e-9)
        problems = [HeatProblem3D(tube(inner_m, middle_m); conductivity_W_mK=50.0, boundary_conditions=[TemperatureBC(side(inner_m), 400.0)]),
                    HeatProblem3D(tube(middle_m, outer_m); conductivity_W_mK=2.0, boundary_conditions=[TemperatureBC(side(outer_m), 300.0)])]
        for resistance in (0.0, 1e-3)
            assembly = HeatAssembly(["inside", "outside"], problems; resistances=Dict((1, 2) => resistance))
            whole = log(middle_m / inner_m) / (2π * 50.0 * height_m) + resistance / (2π * middle_m * height_m) + log(outer_m / middle_m) / (2π * 2.0 * height_m)
            sizes_m = [0.0051, 0.00255, 0.001275]
            errors = map(sizes_m) do size_m
                solution = solve_steady(assembly, even_space(assembly, (size_m, 0.84 * size_m)))
                abs(only(link_heat(solution)) * whole / 100 - 1)
            end
            @test errors[end] < 5e-5
            @test all(>(1.7), observed_orders(sizes_m, errors))
        end
    end

    @testset "비정상과 복사도 부품마다 이어진다" begin
        # 두 조각으로 자른 막대는 한 덩어리와 같은 답을 준다.
        steel(shape, conditions) = HeatProblem3D(shape; conductivity_W_mK=20.0, density_heat_capacity_J_m3K=4e6, initial_temperature_K=300.0, boundary_conditions=conditions)
        hot, radiating = TemperatureBC(face(1, 0.0), 900.0), RadiationBC(face(1, 0.04), 0.8, 300.0)
        whole = steel(corners_box((0.0, 0.0, 0.0), (0.04, 0.01, 0.01)), [hot, radiating])
        assembly = HeatAssembly(["left", "right"], [steel(corners_box((0.0, 0.0, 0.0), (0.02, 0.01, 0.01)), [hot]), steel(corners_box((0.02, 0.0, 0.0), (0.04, 0.01, 0.01)), [radiating])])
        whole_space, space = Q1Space(whole, uniform_heat_octree(whole.shape, 0; root_size_m=0.0025)), even_space(assembly, (0.0025, 0.0025))
        times = (end_time_s=60.0, time_step_s=2.0)
        one, two = solve_transient(whole, whole_space; times...), solve_transient(assembly, space; times...)
        for x in ((0.011, 0.004, 0.004), (0.0399, 0.004, 0.004))
            @test surface_temperature(space, two.temperatures_K[end], x) ≈ surface_temperature(whole_space, one.temperatures_K[end], x) atol = 0.5
        end
        heat_W, source_W = boundary_heat(solve_steady(assembly, space))
        @test source_W == 0
        @test sum(heat_W) ≈ 0 atol = 1e-6 * maximum(heat_W)
    end

    @testset "케이스 파일과 다른 해석에 넘기는 온도" begin
        text(solver, extra) = """
            [case]
            name = "layers"
            solver = "$(solver)"
            [material]
            density = 8000.0
            specific_heat = 500.0
            [[part]]
            name = "copper"
            [part.geometry]
            shapes = [{ type = "box", center = [0.025, 0.01, 0.01], size = [0.05, 0.02, 0.02] }]
            [part.material]
            conductivity = 398.0
            [[part]]
            name = "invar"
            [part.geometry]
            shapes = [{ type = "box", center = [0.07, 0.01, 0.01], size = [0.04, 0.02, 0.02] }]
            [part.material]
            conductivity = 13.5
            [[boundary]]
            part = "invar"
            kind = "temperature"
            temperature = 300.0
            region = { type = "box", center = [0.09, 0.0, 0.0], size = [1e-9, 1.0, 1.0] }
            [[boundary]]
            part = "copper"
            kind = "temperature"
            temperature = 400.0
            region = { type = "box", center = [0.0, 0.0, 0.0], size = [1e-9, 1.0, 1.0] }
            $(extra)
            """
        contact = "[[contact]]\nparts = [\"invar\", \"copper\"]\nconductance = 1000.0\n"
        mktempdir() do folder
            function solve_text(content)
                path = joinpath(folder, "layers.toml")
                write(path, content)
                case = load_case(path)
                result = run_case(case)
                return result, result_summary(case, result)
            end
            result, summary = solve_text(text("heat3d_steady", contact * "[[probe]]\nname = \"joint\"\npoint = [0.05, 0.01, 0.01]\npart = \"copper\"\n"))
            heat_W = 0.02^2 * 100 / (0.05 / 398 + 1e-3 + 0.04 / 13.5)
            @test boundary_heat(result.steady)[1] ≈ [-heat_W, heat_W] rtol = 1e-5 # 케이스에 적은 차례
            @test only(result.probe_values_K) ≈ 400 - heat_W / 0.02^2 * 0.05 / 398 rtol = 2e-5
            @test occursin("contact.copper.invar", summary)
            @test coarser_temperature_change(result).largest_K < 0.05
            field = NuriCore.temperature_field(result)
            @test field((0.0, 0.01, 0.01)) ≈ 400 rtol = 1e-7
            @test_throws ArgumentError field((0.2, 0.0, 0.0))
            @test_throws ArgumentError NuriCore.temperature_field(result; time_s=1.0)

            times = "[time]\nend_time = 100.0\ntime_step = 5.0\ninitial_temperature = 300.0\n"
            result, _ = solve_text(text("heat3d_transient", contact * times))
            early, late = [NuriCore.temperature_field(result; time_s=time_s)((0.03, 0.01, 0.01)) for time_s in (5.0, 10.0)]
            @test NuriCore.temperature_field(result; time_s=7.5)((0.03, 0.01, 0.01)) ≈ (early + late) / 2
            @test NuriCore.temperature_field(result)((0.03, 0.01, 0.01)) > late > early > 300
            @test_throws ArgumentError NuriCore.temperature_field(result; time_s=101.0)

            for wrong in ("[goal]\nregion = { type = \"box\", center = [0.0, 0.0, 0.0], size = [1.0, 1.0, 1.0] }\n", "[[contact]]\nparts = [\"copper\", \"lead\"]\n", contact * contact,
                          "[[contact]]\nparts = [\"invar\", \"copper\"]\nconductance = 0.0\n[[boundary]]\nkind = \"temperature\"\ntemperature = 1.0\n")
                @test_throws ArgumentError solve_text(text("heat3d_steady", wrong))
            end
            # 한쪽만 온도를 정하고 열이 넘어가지 않으면 답이 하나가 아니다.
            one_side = replace(text("heat3d_steady", "[[contact]]\nparts = [\"invar\", \"copper\"]\nconductance = 0.0\n"), "kind = \"temperature\"\ntemperature = 300.0" => "kind = \"heat_flux\"\nflux = 10.0")
            @test_throws ArgumentError solve_text(one_side)
        end
    end

    @testset "STEP 조립품의 입체가 부품이 된다" begin
        repository = normpath(joinpath(@__DIR__, "..", "..", ".."))
        geometry = Dict{String, Any}("step" => joinpath(repository, "examples", "step", "two_layer_strip.step"))
        boundary(faces, value; more...) = Dict{String, Any}("faces" => faces, "kind" => "temperature", "temperature" => value, (String(key) => entry for (key, entry) in more)...)
        base = Dict{String, Any}("geometry" => geometry, "material" => Dict{String, Any}("conductivity" => 10.0), "mesh" => Dict{String, Any}("surface_level" => 3, "interior_level" => 3))
        case(changes...) = merge(base, Dict{String, Any}(changes...))
        @test NuriHeat3D.is_heat_assembly(base)
        @test !NuriHeat3D.is_heat_assembly(case("goal" => Dict{String, Any}()))
        # 조건 하나가 두 부품의 끝 면에 걸치면 열을 더해서 한 번호로 낸다.
        upper = Dict{String, Any}("solid" => 2, "name" => "upper", "material" => Dict{String, Any}("conductivity" => 30.0))
        ends = Any[boundary([1, 7], 400.0), boundary([2, 8], 300.0)]
        result = NuriHeat3D.run_any_heat_case(case("part" => Any[upper], "boundary" => ends); transient=false)
        heat_W = (10.0 + 30.0) * 0.01 * 0.002 * 100 / 0.1
        @test boundary_heat(result.steady)[1] ≈ [heat_W, -heat_W] rtol = 1e-4
        @test result.problem.names == ["solid #37", "upper"]
        @test any(decision -> decision.name == "part.upper.boundary.1.faces" && decision.value == [7], result.decisions.decisions)
        @test_throws "not on part" NuriHeat3D.run_any_heat_case(case("part" => Any[upper], "boundary" => Any[boundary([1], 400.0; part="upper")]); transient=false)
        @test_throws ArgumentError NuriHeat3D.run_any_heat_case(case("boundary" => Any[Dict{String, Any}("kind" => "temperature", "temperature" => 300.0)]); transient=false)
        settings = Dict(decision.name => decision for decision in NuriHeat3D.heat_assembly_settings(base).decisions)
        @test settings["mesh.root_cells"].value == 8 && !settings["mesh.goal_refinement"].value
    end
end
