# 내부 유동의 온도 시험: 반복 풀이, 고른 온도, 열의 균형, 해석해, 케이스 파일.
@testset "내부 유동의 온도" begin
    @testset "GMRES와 불완전 LU" begin
        count = 60
        matrix = NuriFlow3D.sparse([1:count; 2:count; 1:count-1], [1:count; 1:count-1; 2:count], [fill(3.0, count); fill(-2.0, count - 1); fill(-0.5, count - 1)])
        wanted = sin.(1:count)
        right_side = matrix * wanted
        # 삼중 대각 행렬에는 채움이 없으므로 불완전 분해가 정확하다.
        factors = NuriFlow3D.IncompleteLU(matrix)
        @test NuriFlow3D.solve_factors!(copy(right_side), factors) ≈ wanted
        # 대각 성분만 아는 분해로도 수렴한다. 다시 시작하는 경우도 본다.
        diagonal = NuriFlow3D.IncompleteLU(NuriFlow3D.sparse(1:count, 1:count, fill(3.0, count)))
        apply!(result, x) = NuriFlow3D.mul!(result, matrix, x)
        x, iterations, reached = NuriFlow3D.gmres(apply!, right_side, diagonal; tolerance=1e-10, restart=10)
        @test reached && 10 < iterations < 200
        @test x ≈ wanted rtol = 1e-8
        @test !NuriFlow3D.gmres(apply!, right_side, diagonal; tolerance=1e-10, restart=5, max_iterations=5)[3]
        @test NuriFlow3D.gmres(apply!, right_side, nothing; tolerance=1e-10)[1] ≈ wanted rtol = 1e-8
        @test NuriFlow3D.gmres(apply!, right_side, nothing; absolute_tolerance=100.0)[2] == 0
        @test NuriFlow3D.gmres(apply!, zeros(count), diagonal) == (zeros(count), 0, true)
        @test_throws ArgumentError NuriFlow3D.IncompleteLU(NuriFlow3D.sparse([1, 2], [2, 1], [1.0, 1.0]))
    end

    diameter, nu, density, velocity = 0.01, 1e-6, 1000.0, 5e-4
    pipe = boundary_faces(read_step(PIPE_STEP; tolerance_m=5e-6))
    ports = [FlowPort("in", pipe, [3]; velocity=velocity, profile=:developed), FlowPort("out", pipe, [2]; pressure=0.0)]
    region = FluidRegion(pipe, ports)
    settings = (nu=nu, density=density, reference_velocity=velocity, reference_length=diameter)
    uniform = InternalFlowSimulation(region, diameter / 8; settings...)
    tree = internal_octree(region, diameter / 8; cells_across=8)
    refine_box!(tree, (0.014, -0.006, -0.006), (0.026, 0.006, 0.006); level=maximum(key.level for key in tree.leaves) + 1)
    octree = InternalOctreeSimulation(region, tree; settings...)
    # Pe = U D/α = 20
    properties = (conductivity=0.6, specific_heat=2400.0)
    heat_flow = density * 2400.0 * velocity * ports[1].area_m2      # ρ c Q (W/K)

    for (name, simulation) in (("균일 격자", uniform), ("옥트리", octree))
        @testset "$(name)" begin
            run_until_steady!(simulation; end_time=400.0, steady_tolerance=1e-3)
            solve(condition; temperatures=[300.0, nothing]) =
                solve_internal_heat(simulation, [HeatBoundary("wall", [1], condition)]; port_temperatures=temperatures, properties...)

            # 벽과 들어오는 유체의 온도가 같으면 온도가 고르고 열이 흐르지 않는다.
            same = solve(FixedWallTemperature(300.0))
            @test all(value -> isnan(value) || abs(value - 300.0) < 1e-9, same.temperature)
            @test abs(same.wall_heat_W[1]) < 1e-9

            # 칸의 부피는 포트 안쪽만 세고, 합이 형상의 부피와 같다.
            volumes = heat_cell_volumes(simulation)
            @test all(>=(0), volumes)
            @test sum(volumes) ≈ sum(pipe.faces[2].area_m2) * 0.04 rtol = 1e-6
            # 흐름의 모양: 유량을 곱하면 지금의 흐름이고, 섞어도 칸마다 유량의 합이 0이다.
            mesh = NuriFlow3D.HeatMesh(simulation, HeatBoundary[], 1.4e-7)
            pattern, flow_rate = flow_pattern(simulation, 1), port_flow_rate(simulation, 1)
            @test [face.flow_m3_s for face in with_flow(mesh, pattern, flow_rate).faces] ≈ [face.flow_m3_s for face in mesh.faces]
            other = FlowPattern(2 .* pattern.face_shares, 2 .* pattern.port_shares, 3 * pattern.resistance_Pa_s_m3)
            @test NuriFlow3D.blend_patterns(pattern, other, 0) === pattern
            mixed = NuriFlow3D.blend_patterns(pattern, other, 0.5)
            @test mixed.resistance_Pa_s_m3 ≈ 2 * pattern.resistance_Pa_s_m3
            balance(faces, ports) = begin
                sums = zeros(length(mesh.centers))
                foreach(face -> (sums[face.lower] -= face.flow_m3_s; sums[face.upper] += face.flow_m3_s), faces)
                foreach(face -> sums[face.cell] += face.inflow_m3_s, ports)
                maximum(abs, sums)
            end
            changed = with_flow(mesh, mixed, 1.0)
            @test balance(changed.faces, changed.port_faces) ≈ 1.5 / flow_rate * balance(mesh.faces, mesh.port_faces) rtol = 1e-3
            @test_throws ArgumentError flow_pattern(simulation, 2)

            # 열유속: 출구 온도는 열의 균형으로 정해진다. 벽 넓이는 삼각형 넓이의 합이다.
            flux = solve(WallHeatFlux(1000.0))
            area = sum(pipe.faces[1].area_m2)
            @test flux.wall_heat_W[1] ≈ 1000.0 * area rtol = 1e-10
            @test flux.port_temperatures_K[2] ≈ 300.0 + 1000.0 * area / heat_flow rtol = 1e-6
            @test flux.port_temperatures_K[1] ≈ 300.0
            # 발달한 흐름의 T_벽 − T_평균 = q D/(4.364 k), 관 가운데
            middle = [sample for sample in flux.wall if 0.018 < sample.center[1] < 0.022]
            bulk = 300.0 + 1000.0 * area / heat_flow / 2
            @test sum(sample.temperature_K * sample.area_m2 for sample in middle) / sum(sample.area_m2 for sample in middle) - bulk ≈
                  1000.0 * diameter / (4.364 * 0.6) rtol = 0.06

            # 정한 벽 온도와 대류: 기준해는 `benchmarks/bench_flow3d_heat.jl`의 `pipe_reference`
            hot = solve(FixedWallTemperature(400.0))
            @test (hot.port_temperatures_K[2] - 300) / 100 ≈ 0.9566 rtol = 0.01
            @test abs(hot.balance_W) < 1e-5 * hot.wall_heat_W[1]
            @test all(value -> value ≈ 400.0, hot.wall_temperatures_K[1])
            @test maximum(value -> isnan(value) ? 0.0 : value, hot.temperature) < 400.5
            convection = solve(WallConvection(240.0, 400.0))
            @test (convection.port_temperatures_K[2] - 300) / 100 ≈ 0.8046 rtol = 0.02
            @test 300 < convection.wall_temperatures_K[1][2] < convection.wall_temperatures_K[1][3] < 400
            # 온도는 조건에 대해 1차식이다: 100 K 대신 200 K를 주면 차이가 두 배다.
            twice = solve(WallConvection(240.0, 500.0))
            @test twice.port_temperatures_K[2] - 300 ≈ 2 * (convection.port_temperatures_K[2] - 300) rtol = 1e-6
            # h가 아주 크면 벽 온도를 정한 것과 비슷하고, 0이면 단열이다.
            @test solve(WallConvection(1e7, 400.0)).port_temperatures_K[2] ≈ hot.port_temperatures_K[2] rtol = 3e-3
            @test solve(WallConvection(0.0, 400.0)).port_temperatures_K[2] ≈ 300.0

            # 축 위의 온도는 평균보다 낮다. 벽 층의 칸 수는 약 1/(Nu h/D)이다.
            @test 300 < temperature_at(hot, (0.02, 0.0, 0.0)) < temperature_at(hot, (0.02, 0.0, 0.004)) < 400
            @test 1 < thermal_layer_cells(hot, 1) < 5

            # 벽 조각마다 온도를 주고 되풀이해 푼다. 모두 400 K이면 한 온도를 준 것과 같고, 온도는 벽의 값에 대해 1차식이다.
            solver = InternalHeatSolver(simulation, [HeatBoundary("wall", [1], FixedWallTemperature(0.0))]; properties...)
            centers = [patch.center for patch in wall_patches(solver, 1)]
            with(values) = solve_internal_heat(solver, [300.0, nothing]; conditions=Dict(1 => WallTemperatureField(values)))
            @test with(fill(400.0, length(centers))).port_temperatures_K ≈ hot.port_temperatures_K rtol = 1e-9
            rising = with([300.0 + 2500.0 * center[1] for center in centers])
            falling = with([400.0 - 2500.0 * center[1] for center in centers])
            @test rising.wall_heat_W[1] + falling.wall_heat_W[1] ≈ hot.wall_heat_W[1] rtol = 1e-6
            @test abs(rising.balance_W) < 1e-5 * rising.wall_heat_W[1]
            @test_throws ArgumentError with([400.0])
            @test_throws ArgumentError solve_internal_heat(solver, [300.0, nothing]; conditions=Dict(1 => WallHeatFlux(10.0)))

            @test_throws ArgumentError solve(FixedWallTemperature(400.0); temperatures=[nothing, 300.0])
            @test_throws ArgumentError solve(FixedWallTemperature(400.0); temperatures=[300.0])
            @test_throws ArgumentError solve_internal_heat(simulation, [HeatBoundary("in", [3], WallHeatFlux(1.0))]; port_temperatures=[300.0, nothing], properties...)
            @test_throws ArgumentError solve_internal_heat(simulation, [HeatBoundary("a", [1], WallHeatFlux(1.0)), HeatBoundary("b", [1], WallHeatFlux(1.0))];
                                                           port_temperatures=[300.0, nothing], properties...)
        end
    end
    @test_throws ArgumentError WallConvection(-1.0, 300.0)

    # 막힌 포트 (속도 0)가 있어도 평균 온도와 포트 온도는 유한한 값이다.
    @testset "막힌 포트" begin
        tee = boundary_faces(read_step(joinpath(dirname(PIPE_STEP), "pipe_tee.step"); tolerance_m=2e-5))
        openings = [FlowPort("in", tee, [2]; velocity=velocity, profile=:uniform), FlowPort("out", tee, [3]; pressure=0.0),
                    FlowPort("closed", tee, [5]; velocity=0.0, profile=:uniform)]
        width = sqrt(4 * openings[1].area_m2 / pi)
        blocked = InternalFlowSimulation(FluidRegion(tee, openings), width / 6; nu=nu, density=density, reference_velocity=velocity, reference_length=width)
        run_until_steady!(blocked; end_time=400.0, steady_tolerance=1e-2)
        walls = setdiff(1:length(tee.faces), [2, 3, 5])
        solution = solve_internal_heat(blocked, [HeatBoundary("wall", walls, FixedWallTemperature(350.0))];
                                       port_temperatures=[300.0, nothing, nothing], conductivity=0.6, specific_heat=2400.0)
        @test all(value -> 299.9 < value < 350.1, solution.port_temperatures_K)
        @test solution.mean_temperature_K ≈ (300 + solution.port_temperatures_K[2]) / 2 rtol = 1e-6
    end

    @testset "케이스 파일" begin
        directory = mktempdir()
        case(; fluid=Dict(), inlet=Dict("temperature" => 300.0), heat=Dict("kind" => "temperature", "temperature" => 350.0), time=Dict(), grid="octree") = Dict{String, Any}(
            "geometry" => Dict{String, Any}("step" => PIPE_STEP, "step_tolerance" => 5e-6),
            "fluid" => merge(Dict{String, Any}("viscosity" => nu, "density" => density, "conductivity" => 0.6, "specific_heat" => 2400.0), fluid),
            "port" => Any[merge(Dict{String, Any}("name" => "in", "faces" => Any[3], "type" => "inflow", "velocity" => velocity), inlet),
                          Dict{String, Any}("name" => "out", "faces" => Any[2], "type" => "outflow")],
            "heat" => Any[merge(Dict{String, Any}("name" => "wall", "faces" => Any[1]), heat)],
            "grid" => Dict{String, Any}("type" => grid, "cell_size" => diameter / 8),
            "time" => merge(Dict{String, Any}("steady_tolerance" => 1e-2), time),
            "report" => Dict{String, Any}("probes" => Any[Dict{String, Any}("name" => "axis", "point" => Any[0.02, 0.0, 0.0])]),
            "output" => Dict{String, Any}("vtk" => "heat.vtk"))
        result = run_flow3d(case(; grid="uniform"); base_directory=directory)
        report = Dict(result.report)
        @test (report["out_temperature_K"] - 300) / 50 ≈ 0.9566 rtol = 0.01
        @test report["in_temperature_K"] ≈ 300
        @test report["wall_heat_W"] ≈ heat_flow * (report["out_temperature_K"] - 300) rtol = 1e-3
        @test 300 < report["axis_temperature_K"] < 350
        @test report["wall_temperature_max_K"] ≈ 350
        @test result.heat isa HeatSolution
        text = readlines(joinpath(directory, "heat.vtk"))
        start = findfirst(startswith("SCALARS temperature"), text)
        @test length(text) == start + 1 + prod(result.simulation.grid.dims)
        @test all(line -> 299.9 < parse(Float64, line) < 350.5, text[start+2:end])

        # 빠른 흐름: 벽의 얇은 층에 칸이 모자라다고 알린다. 자동 칸 크기는 더 가늘다.
        fast = run_flow3d(case(; fluid=Dict("specific_heat" => 1e6)); base_directory=directory)
        @test any(decision -> decision.name == "heat.wall.layer_cells", fast.decisions.decisions)
        @test !any(decision -> decision.name == "heat.wall.layer_cells", result.decisions.decisions)
        @test NuriFlow3D.thermal_cells_across((prandtl=1.0,), velocity, diameter, 0.04, nu) == NuriFlow3D.AUTO_CELLS_ACROSS_PORT
        @test NuriFlow3D.thermal_cells_across((prandtl=1000.0,), velocity, diameter, 0.04, nu) == ceil(Int, 2.5 * 1.62 * cbrt(5000 / 4))

        for wrong in (case(; inlet=Dict()), case(; heat=Dict("kind" => "radiation")), case(; heat=Dict("kind" => "convection", "h" => 10.0)),
                      case(; heat=Dict("kind" => "heat_flux", "flux" => 1.0, "h" => 10.0)), case(; fluid=Dict("conductivity" => 0.0)),
                      case(; time=Dict("mode" => "transient")))
            @test_throws ArgumentError run_flow3d(wrong; base_directory=directory)
        end
        missing_property = case()
        delete!(missing_property["fluid"], "specific_heat")
        @test_throws ArgumentError run_flow3d(missing_property; base_directory=directory)
    end
end
