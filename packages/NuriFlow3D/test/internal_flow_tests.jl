# 내부 유동 시험: STEP·STL 형상 안쪽의 흐름, 면 번호로 고른 포트와 미끄러지는 벽, 케이스 파일.
const PIPE_STEP = joinpath(@__DIR__, "..", "..", "..", "examples", "step", "straight_pipe.step")

# 한 변이 `side`인 정육면체 (`offsets`의 x 위치마다 하나)의 STL. 면 번호는 z_min, z_max, y_min, y_max, x_min, x_max 순서다.
function write_cube_stl(path, side; offsets=(0.0,))
    quads = [((0, 0, 0), (0, 1, 0), (1, 1, 0), (1, 0, 0)), ((0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)),
             ((0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)), ((0, 1, 0), (0, 1, 1), (1, 1, 1), (1, 1, 0)),
             ((0, 0, 0), (0, 0, 1), (0, 1, 1), (0, 1, 0)), ((1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1))]
    open(path, "w") do io
        println(io, "solid cube")
        for offset in offsets, (a, b, c, d) in quads, triangle in ((a, b, c), (a, c, d))
            println(io, "facet normal 0 0 0\nouter loop")
            for corner in triangle
                println(io, "vertex ", join(corner .* side .+ (offset, 0.0, 0.0), " "))
            end
            println(io, "endloop\nendfacet")
        end
        println(io, "endsolid cube")
    end
    return path
end

@testset "내부 유동" begin
    # 관: 지름 10 mm, 길이 40 mm, 축 x. 면 1 = 벽, 2 = x 40 mm, 3 = x 0.
    diameter = 0.01
    pipe = boundary_faces(read_step(PIPE_STEP; tolerance_m=5e-6))
    nu = 1e-6
    density = 1000.0

    @testset "포트와 벽" begin
        inlet = FlowPort("in", pipe, [3]; velocity=0.01)
        @test (inlet.axis, inlet.side) == (1, -1)
        @test inlet.area_m2 ≈ pi * diameter^2 / 4 rtol = 3e-3
        @test hydraulic_diameter(inlet) ≈ diameter rtol = 3e-3
        outlet = FlowPort("out", pipe, [2]; pressure=0.0)
        region = FluidRegion(pipe, [inlet, outlet])
        @test wall_distance(region, (0.02, 0.0, 0.0), 1e-3) ≈ diameter / 2 rtol = 3e-3
        @test wall_distance(region, (0.02, 0.006, 0.0), 1e-3) ≈ -0.001 rtol = 0.02
        # 포트는 벽이 아니고, 포트 바깥으로 단면이 이어진다.
        @test wall_distance(region, (0.0001, 0.0, 0.0), 1e-3) ≈ diameter / 2 rtol = 3e-3
        @test wall_distance(region, (-0.002, 0.003, 0.0), 1e-3) ≈ 0.002 rtol = 0.02
        # 축 둘레로 도는 벽의 속도는 면에 나란하다. 다른 축으로는 돌 수 없다.
        spinning = SlidingWall(pipe, [1]; angular_velocity=(2.0, 0.0, 0.0))
        @test NuriFlow3D.wall_velocity(spinning, (0.01, 0.005, 0.0))[3] ≈ 0.01
        @test_throws ArgumentError SlidingWall(pipe, [1]; angular_velocity=(0.0, 2.0, 0.0))
        @test_throws ArgumentError SlidingWall(pipe, [2]; velocity=(1.0, 0.0, 0.0))
        @test_throws ArgumentError FlowPort("wall", pipe, [1]; pressure=0.0)
        @test_throws ArgumentError FlowPort("both", pipe, [2]; pressure=0.0, velocity=1.0)
        @test_throws ArgumentError FlowPort("none", pipe, [2])
        @test_throws ArgumentError FlowPort("two planes", pipe, [2, 3]; pressure=0.0)
        @test_throws ArgumentError FluidRegion(pipe, [inlet, FlowPort("again", pipe, [3]; pressure=0.0)])
    end

    @testset "다른 유체 부분에 막힌 포트" begin
        cubes = boundary_faces(read_stl(write_cube_stl(tempname() * ".stl", 0.01; offsets=(0.0, 0.03))))
        inward(position) = findfirst(face -> abs(face.direction[1]) > 0.9 && abs(face.center[1] - position) < 1e-6, cubes.faces)
        build(faces) = InternalFlowSimulation(FluidRegion(cubes, [FlowPort("a", cubes, [faces[1]]; velocity=0.01), FlowPort("b", cubes, [faces[2]]; pressure=0.0)]),
                                              0.00125; nu=nu, reference_velocity=0.01, reference_length=0.01)
        @test_throws ArgumentError build((inward(0.0), inward(0.01)))
    end

    @testset "곧은 관의 압력 강하 (Hagen-Poiseuille)" begin
        velocity = 5 * nu / diameter
        region = FluidRegion(pipe, [FlowPort("in", pipe, [3]; velocity=velocity, profile=:developed), FlowPort("out", pipe, [2]; pressure=2e-6)])
        simulation = InternalFlowSimulation(region, diameter / 12.3; nu=nu, density=density, reference_velocity=velocity, reference_length=diameter)
        status = run_until_steady!(simulation; end_time=400.0)
        @test status.steady
        exact = 32 * density * nu * velocity * 0.04 / diameter^2
        @test port_pressure(simulation, 1) - port_pressure(simulation, 2) ≈ exact rtol = 0.02
        # 압력은 영역 경계가 아니라 포트 면에서 맞는다.
        @test port_pressure(simulation, 2) ≈ 2e-6 * density rtol = 1e-3
        flow_rate = velocity * pi * diameter^2 / 4
        @test port_flow_rate(simulation, 1) ≈ flow_rate rtol = 3e-3
        @test port_flow_rate(simulation, 1) + port_flow_rate(simulation, 2) ≈ 0 atol = 1e-6 * flow_rate
        @test velocity_at(simulation, (0.02, 0.0, 0.0))[1] ≈ 2 * velocity rtol = 0.02
        @test maximum(abs, velocity_at(simulation, (0.02, 0.0, 0.0))[2:3]) < 1e-3 * velocity
    end

    @testset "미끄러지는 벽: 격자에 맞춘 풀이와 비교" begin
        side = 0.01
        velocity = 0.01
        cube = boundary_faces(read_stl(write_cube_stl(tempname() * ".stl", side)))
        top = findfirst(face -> face.direction[2] > 0.9, cube.faces)
        region = FluidRegion(cube, FlowPort[], [SlidingWall(cube, [top]; velocity=(velocity, 0.0, 0.0))])
        # 칸 크기가 변을 나누지 않게 하여 벽이 칸 가운데를 지나게 한다.
        simulation = InternalFlowSimulation(region, side / 16.4; nu=nu, reference_velocity=velocity, reference_length=side)
        run_until_steady!(simulation; end_time=20.0, steady_tolerance=1e-3)
        aligned = FlowSimulation(StaggeredGrid((0.0, 0.0, 0.0), side / 16, (16, 16, 16)),
            closed_box_boundaries(; lid_axis=2, lid_velocity=(velocity, 0.0, 0.0)); nu=nu, reference_velocity=velocity)
        run_until_steady!(aligned; end_time=20.0, steady_tolerance=1e-3, length_scale=side)
        for y in (0.002, 0.005, 0.007)
            point = (0.005, y, 0.005)
            @test velocity_at(simulation, point)[1] ≈ velocity_at(aligned, point)[1] atol = 0.015 * velocity
        end
    end

    @testset "케이스 파일" begin
        table(pairs...) = Dict{String, Any}(pairs...)
        pressure_drop = 0.0064      # Pa. 평균 속도 32 μ U L/D² = Δp에서 U = 5e-4 m/s
        case() = table("fluid" => table("viscosity" => nu, "density" => density), "geometry" => table("step" => PIPE_STEP),
            "port" => Any[table("name" => "high", "faces" => [3], "type" => "pressure", "pressure" => pressure_drop),
                          table("name" => "low", "faces" => [2], "type" => "outflow")],
            "grid" => table("cell_size" => diameter / 12.3), "time" => table("end_time" => 300.0),
            "report" => table("probes" => Any[table("name" => "middle", "point" => [0.02, 0.0, 0.0])],
                              "pressure_differences" => Any[table("name" => "half", "first" => [0.01, 0.0, 0.0], "second" => [0.03, 0.0, 0.0])]))
        result = run_flow3d(case())
        report = Dict(result.report)
        @test result.run_status.steady
        @test report["high_flow_rate_m3_s"] ≈ 5e-4 * pi * diameter^2 / 4 rtol = 0.03
        @test report["pressure_drop_high_to_low_Pa"] ≈ pressure_drop rtol = 1e-2
        @test report["half"] ≈ pressure_drop / 2 rtol = 0.02
        @test report["middle_ux"] ≈ 1e-3 rtol = 0.03
        @test occursin("low_flow_rate_m3_s", flow3d_summary(result))

        # 유입 유량과 자동 설정
        automatic = case()
        automatic["port"][1] = table("faces" => [3], "type" => "inflow", "flow_rate" => 4e-8)
        automatic["time"] = table("end_time" => 0.2)
        automatic["output"] = table("vtk" => tempname() * ".vtk")
        delete!(automatic, "grid")
        delete!(automatic, "report")
        result = run_flow3d(automatic)
        chosen = Dict(decision.name => decision.value for decision in result.decisions)
        @test chosen["port.port1.profile"] == "developed"
        @test chosen["grid.cell_size"] ≈ diameter / 16 rtol = 3e-3
        @test "result.steady" in keys(chosen)
        @test Dict(result.report)["port1_flow_rate_m3_s"] ≈ 4e-8 rtol = 1e-9
        @test isfile(automatic["output"]["vtk"])
        log = NuriFlow3D.NuriCore.DecisionLog()
        entry = table("name" => "fast", "faces" => [3], "type" => "inflow", "velocity" => 1.0)
        @test NuriFlow3D.port_from_table(pipe, entry, 1, nu, density, log).profile == :uniform
        NuriFlow3D.warn_turbulence!(log, 1.0, diameter, nu)
        @test "flow.reynolds_number" in [decision.name for decision in log.decisions]

        # 잘못 쓴 표는 오류를 낸다.
        function broken(change!)
            params = case()
            change!(params)
            return params
        end
        for change! in (params -> params["domain"] = table("lower" => [0, 0, 0], "upper" => [1, 1, 1]),
                        params -> params["grid"]["type"] = "octree",
                        params -> params["time"]["mode"] = "transient",
                        params -> delete!(params, "geometry"),
                        params -> params["port"][1]["pressure"] = 0.0,
                        params -> params["port"][1]["type"] = "inlet",
                        params -> params["port"][1]["speed"] = 1.0,
                        params -> params["port"][1]["velocity"] = 1.0,
                        params -> params["port"][1]["faces"] = [9],
                        params -> params["port"][2]["name"] = "high",
                        params -> params["report"]["probes"][1]["point"] = [0.02, 0.02, 0.0],
                        params -> params["port"][1] = table("faces" => [3], "type" => "inflow", "velocity" => -1.0),
                        params -> params["port"] = Any[table("faces" => [3], "type" => "inflow", "velocity" => 1.0)],
                        params -> params["wall"] = Any[table("faces" => [1], "angular_velocity" => [1.0, 0.0, 0.0])])
            params = broken(change!)
            params["time"]["end_time"] = 0.01
            @test_throws ArgumentError run_flow3d(params)
        end
    end
end
