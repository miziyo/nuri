# 내부 유동 시험: STEP·STL 형상 안쪽의 흐름, 면 번호로 고른 포트와 미끄러지는 벽, 케이스 파일.
const PIPE_STEP = joinpath(@__DIR__, "..", "..", "..", "examples", "step", "straight_pipe.step")

# 한 변이 `side`인 정육면체 (`offsets`의 x 위치마다 하나)의 STL. 면 번호는 z_min, z_max, y_min, y_max, x_min, x_max 순서다.
# `lifts`는 정육면체마다의 y 이동이다. `turn`은 z축으로 돌린 각도 (rad)이고, `depth`는 z 방향 두께다.
function write_cube_stl(path, side; offsets=(0.0,), lifts=zero.(offsets), turn=0.0, depth=side)
    quads = [((0, 0, 0), (0, 1, 0), (1, 1, 0), (1, 0, 0)), ((0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)),
             ((0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)), ((0, 1, 0), (0, 1, 1), (1, 1, 1), (1, 1, 0)),
             ((0, 0, 0), (0, 0, 1), (0, 1, 1), (0, 1, 0)), ((1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1))]
    open(path, "w") do io
        println(io, "solid cube")
        for (offset, lift) in zip(offsets, lifts), (a, b, c, d) in quads, triangle in ((a, b, c), (a, c, d))
            println(io, "facet normal 0 0 0\nouter loop")
            for corner in triangle
                x, y, z = corner .* (side, side, depth)
                println(io, "vertex ", join((x * cos(turn) - y * sin(turn) + offset, x * sin(turn) + y * cos(turn) + lift, z), " "))
            end
            println(io, "endloop\nendfacet")
        end
        println(io, "endsolid cube")
    end
    return path
end

# 네모난 통로 (0부터 `lengths`까지) 안에 네모난 기둥이 선 2D 흐름의 STL
function write_post_stl(path, lengths, post_lower, post_upper)
    xs, ys = (0.0, post_lower[1], post_upper[1], lengths[1]), (0.0, post_lower[2], post_upper[2], lengths[2])
    depth = lengths[3]
    quads = Vector{NTuple{3, Float64}}[]
    is_fluid(i, j) = 1 <= i <= 3 && 1 <= j <= 3 && (i, j) != (2, 2)
    side(a, b) = push!(quads, [(a..., 0.0), (b..., 0.0), (b..., depth), (a..., depth)])
    for i in 1:3, j in 1:3
        if !is_fluid(i, j)
            continue
        end
        corners = [(xs[i], ys[j]), (xs[i + 1], ys[j]), (xs[i + 1], ys[j + 1]), (xs[i], ys[j + 1])]
        push!(quads, [(corner..., 0.0) for corner in reverse(corners)], [(corner..., depth) for corner in corners])
        for (number, (di, dj)) in enumerate(((0, -1), (1, 0), (0, 1), (-1, 0)))
            if !is_fluid(i + di, j + dj)
                side(corners[number], corners[mod1(number + 1, 4)])
            end
        end
    end
    open(path, "w") do io
        println(io, "solid post")
        for quad in quads, triangle in (quad[[1, 2, 3]], quad[[1, 3, 4]])
            println(io, "facet normal 0 0 0\nouter loop")
            foreach(vertex -> println(io, "vertex ", join(vertex, " ")), triangle)
            println(io, "endloop\nendfacet")
        end
        println(io, "endsolid post")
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

    @testset "몸을 둘러싼 상자로 잰 힘" begin
        # 위아래와 앞뒤가 대칭면인 통로 안의 네모난 기둥. 기둥이 받는 저항은 두 포트의 압력과 운동량의 차이와 같다.
        speed, viscosity, h = 0.01, 1e-5, 0.001
        path = write_post_stl(tempname() * ".stl", (0.06, 0.03, h), (0.02, 0.01, 0.0), (0.03, 0.02, h))
        catalog = boundary_faces(read_stl(path))
        # 축에 수직인 자리 하나에 있는 면의 번호
        facing(axis, place) = unique(face for (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
                                     if all(vertex -> abs(catalog.vertices[vertex][axis] - place) < 1e-9, triangle))
        inlet, outlet = facing(1, 0.0), facing(1, 0.06)
        mirrors = [facing(3, 0.0); facing(3, h); facing(2, 0.0); facing(2, 0.03)]
        params = Dict("case" => Dict("solver" => "flow3d"), "fluid" => Dict("viscosity" => viscosity, "density" => density), "geometry" => Dict("stl" => path),
                      "port" => [Dict("name" => "in", "faces" => inlet, "type" => "inflow", "velocity" => speed, "profile" => "uniform"),
                                 Dict("name" => "out", "faces" => outlet, "type" => "pressure")],
                      "symmetry" => Dict("faces" => mirrors), "grid" => Dict("cell_size" => h), "time" => Dict("end_time" => 200.0),
                      "report" => Dict("forces" => [Dict("name" => "small", "box_lower" => [0.017, 0.007, 0.0], "box_upper" => [0.033, 0.023, h]),
                                                    Dict("name" => "large", "box_lower" => [0.01, 0.004, 0.0], "box_upper" => [0.045, 0.026, h]),
                                                    Dict("name" => "wall")]))
        result = run_flow3d(params)
        @test result.run_status.steady
        report = Dict(result.report)
        simulation = result.simulation
        area = 0.03 * h
        momentum(x) = sum(y -> velocity_at(simulation, (x, y, h / 2))[1]^2, (h / 2):h:0.03) * h^2 * density
        drag = (port_pressure(simulation, 1) - port_pressure(simulation, 2)) * area + momentum(0.0) - momentum(0.06)
        @test report["small_force_x_N"] ≈ drag rtol = 0.02
        @test report["large_force_x_N"] ≈ drag rtol = 0.02
        @test abs(report["large_force_y_N"]) < 1e-3 * drag
        @test report["wall_force_x_N"] ≈ drag rtol = 0.15
        # 상자의 면이 벽을 자르거나 유체를 벗어나면 오류다.
        @test_throws ArgumentError enclosed_force(simulation, (0.025, 0.004, 0.0), (0.045, 0.026, h), "cut")
        @test_throws ArgumentError enclosed_force(simulation, (-1.0, 0.004, 0.0), (0.045, 0.026, h), "outside")
        for wrong in (Dict("name" => "a", "box_lower" => [0.0, 0.0, 0.0]), Dict("name" => "a", "box_lower" => [0.01, 0.004, 0.0], "box_upper" => [0.045, 0.026, h], "faces" => [1]))
            params["report"]["forces"] = [wrong]
            params["time"]["end_time"] = 0.01
            @test_throws ArgumentError run_flow3d(params)
        end
    end

    @testset "대칭면으로 푸는 2D 흐름과 전압력" begin
        # 두 판 사이의 층류: 평균 속도 = Δp H² / (12 ν L). z의 두 면이 대칭이고 y의 두 면이 벽이다.
        side, speed, viscosity = 0.01, 0.01, 1e-5
        cube = boundary_faces(read_stl(write_cube_stl(tempname() * ".stl", side)))
        drop = 12 * viscosity * speed / side
        flow(inlet) = InternalFlowSimulation(FluidRegion(cube, [inlet, FlowPort("out", cube, [6]; pressure=0.0, symmetry_faces=[1, 2])], SlidingWall[], [1, 2]),
                                             side / 10; nu=viscosity, reference_velocity=speed, reference_length=side)
        mean_speed(simulation) = port_flow_rate(simulation, 1) / simulation.region.ports[1].area_m2
        plain = flow(FlowPort("in", cube, [5]; pressure=drop, symmetry_faces=[1, 2]))
        @test hydraulic_diameter(plain.region.ports[1]) ≈ 2 * side
        @test run_until_steady!(plain; end_time=100.0).steady
        @test mean_speed(plain) ≈ speed rtol = 0.02
        # 두 벽이 받는 마찰은 두 포트의 압력 차이와 같다. 두께에 칸이 하나뿐이어도 같은 값이 나온다.
        @test wall_force(plain, WallForceSampler(plain)).friction[1] ≈ drop * side^2 rtol = 0.03
        @test_throws ArgumentError WallForceSampler(plain, [1])
        slab = boundary_faces(read_stl(write_cube_stl(tempname() * ".stl", side; depth=side / 10)))
        ports = [FlowPort("in", slab, [5]; pressure=drop, symmetry_faces=[1, 2]), FlowPort("out", slab, [6]; pressure=0.0, symmetry_faces=[1, 2])]
        thin = InternalFlowSimulation(FluidRegion(slab, ports, SlidingWall[], [1, 2]), side / 10; nu=viscosity, reference_velocity=speed, reference_length=side)
        @test thin.grid.dims[3] == 1
        run_until_steady!(thin; end_time=100.0)
        lower = wall_force(thin, WallForceSampler(thin, [3]))
        @test lower.friction[1] ≈ drop * side^2 / 20 rtol = 0.03
        # 아래 벽을 미는 압력: 평균 압력 Δp/2
        @test lower.pressure[2] ≈ -drop / 2 * side^2 / 10 rtol = 0.03
        inside = NuriFlow3D.interior_cells(plain.grid)
        @test maximum(cell -> abs(plain.u[cell, 3]), inside) < 1e-6 * speed
        # 발달한 유입 속도도 대칭면에서 기울기가 0이다. 두 판 사이의 포물선이면 가운데가 평균의 1.5배다.
        developed = flow(FlowPort("in", cube, [5]; velocity=speed, profile=:developed, symmetry_faces=[1, 2]))
        entering = developed.openings[1].velocities
        @test maximum(entering) ≈ 1.5 * speed rtol = 0.02
        @test count(value -> value ≈ maximum(entering), entering) == 2 * 10
        # 전압력으로 주면 면마다 u²/2만큼 정압이 낮다. 포물선 속도의 평균 u²은 1.2 U²이므로 drop (U / speed) + 0.6 U² = 전압력이다.
        total = flow(FlowPort("in", cube, [5]; pressure=drop + speed^2 / 2, is_total_pressure=true, symmetry_faces=[1, 2]))
        @test run_until_steady!(total; end_time=100.0).steady
        total_pressure = drop + speed^2 / 2
        slope = drop / speed
        @test mean_speed(total) ≈ (sqrt(slope^2 + 2.4 * total_pressure) - slope) / 1.2 rtol = 0.01
        @test port_pressure(total, 1) + NuriFlow3D.entering_energy(total, total.openings[1]) ≈ total_pressure rtol = 2e-3
        @test_throws ArgumentError FlowPort("in", cube, [5]; velocity=speed, is_total_pressure=true)
        # 포트이거나 미끄러지는 벽인 면은 대칭면이 될 수 없다.
        @test_throws ArgumentError FluidRegion(cube, [FlowPort("in", cube, [5]; pressure=1.0)], SlidingWall[], [5])
        @test_throws ArgumentError FluidRegion(cube, FlowPort[], [SlidingWall(cube, [2]; velocity=(1.0, 0.0, 0.0))], [2])
        # 대칭면 사이는 정수 개의 칸이다.
        @test NuriFlow3D.symmetric_cell_size(plain.region, 0.003) ≈ side / 4
        @test NuriFlow3D.symmetric_cell_size(plain.region, 1.0) ≈ side
    end

    @testset "다른 유체 부분에 막힌 포트" begin
        cubes = boundary_faces(read_stl(write_cube_stl(tempname() * ".stl", 0.01; offsets=(0.0, 0.03))))
        inward(position) = findfirst(face -> abs(face.direction[1]) > 0.9 && abs(face.center[1] - position) < 1e-6, cubes.faces)
        build(faces) = InternalFlowSimulation(FluidRegion(cubes, [FlowPort("a", cubes, [faces[1]]; velocity=0.01), FlowPort("b", cubes, [faces[2]]; pressure=0.0)]),
                                              0.00125; nu=nu, reference_velocity=0.01, reference_length=0.01)
        @test_throws ArgumentError build((inward(0.0), inward(0.01)))
    end

    @testset "형상의 중간에 있는 포트" begin
        # 유체 부분이 둘이면 첫 정육면체의 유출 면은 형상의 상자 끝이 아니다. 단면을 세 칸만 이으므로 하나만 있을 때와 같은 흐름이다.
        function build(offsets, lifts)
            cubes = boundary_faces(read_stl(write_cube_stl(tempname() * ".stl", 0.01; offsets=offsets, lifts=lifts)))
            low(position) = findfirst(face -> abs(face.direction[1]) > 0.9 && abs(face.center[1] - position) < 1e-6 && face.center[2] < 0.01, cubes.faces)
            ports = [FlowPort("a", cubes, [low(0.0)]; velocity=0.01), FlowPort("b", cubes, [low(0.01)]; pressure=0.0)]
            return InternalFlowSimulation(FluidRegion(cubes, ports), 0.00125; nu=nu, reference_velocity=0.01, reference_length=0.01)
        end
        alone, beside = build((0.0,), (0.0,)), build((0.0, 0.03), (0.0, 0.02))
        @test [port.axis for port in alone.region.ports] == [1, 1]
        @test [port.axis for port in beside.region.ports] == [1, 0]
        @test beside.region.ports[2].area_m2 ≈ 1e-4
        @test run_until_steady!(alone; end_time=100.0).steady
        @test run_until_steady!(beside; end_time=100.0).steady
        pressure_drop(simulation) = port_pressure(simulation, 1) - port_pressure(simulation, 2)
        @test pressure_drop(beside) ≈ pressure_drop(alone) rtol = 0.05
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
        # 가운데 둘레 네 면의 속도와 이론 2U (1 − 4r²/D²). 보간한 값은 포물선을 깎아 읽으므로 면 값을 바로 본다.
        grid = simulation.grid
        for cell in NuriFlow3D.interior_cells(grid)
            position = NuriFlow3D.face_center(grid, cell, 1)
            if maximum(abs, position .- (0.02, 0.0, 0.0)) <= 0.51 * grid.h
                radius = hypot(position[2], position[3])
                @test simulation.u[cell, 1] ≈ 2 * velocity * (1 - (2 * radius / diameter)^2) rtol = 0.01
            end
        end
        @test maximum(abs, velocity_at(simulation, (0.02, 0.0, 0.0))[2:3]) < 1e-3 * velocity
    end

    @testset "잘린 면의 유량과 벽 속의 속도" begin
        # 벽 y = 0.3 h 위의 면: 거리가 y 방향 1차식이면 열린 비율과 가운데가 정확하다.
        distance = [0.2 - 1.0 * (3 - j) for i in 1:5, j in 1:5, k in 1:5, d in 1:3]
        part = NuriFlow3D.open_part(distance, CartesianIndex(3, 3, 3), 1, 1.0)
        @test part.fraction ≈ 0.7
        @test part.shift[1] ≈ 0.15
        @test part.shift[2] ≈ 0.0 atol = 1e-12
        # z 방향으로 기울면 둘째 접선 축으로 옮긴다.
        turned = [0.2 - 1.0 * (k - 3) for i in 1:5, j in 1:5, k in 1:5, d in 1:3]
        part = NuriFlow3D.open_part(turned, CartesianIndex(3, 3, 3), 1, 1.0)
        @test all(isapprox.(part.shift, (0.0, -0.15); atol=1e-12))
    end

    @testset "벽 옆 칸의 마찰 식" begin
        # 벽이 y = 2.3과 y = 4.6 또는 y = 6.2에 있는 틈의 포물선 속도. 두 벽이 칸 사이 어디에 있어도 2계 미분이 정확하다.
        region = FluidRegion(pipe, [FlowPort("in", pipe, [3]; velocity=0.01), FlowPort("out", pipe, [2]; pressure=0.0)])
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1.0, (6, 6, 6))
        for upper_wall in (4.6, 6.2)
            distance = [min(j - 2.3, upper_wall - j) for i in 1:8, j in 1:8, k in 1:8, d in 1:3]
            velocity(j) = (j - 2.3) * (upper_wall - j)
            for j in 3:floor(Int, upper_wall)
                bits, friction, source, scale = NuriFlow3D.wall_friction(grid, region, distance, 1.0, CartesianIndex(4, j, 4), 1, 1.0)
                diffusion = -friction * velocity(j)
                for (side, bit) in ((-1, 0x04), (1, 0x08))
                    if bits & bit != 0
                        diffusion += scale[2] * (velocity(j + side) - velocity(j))
                    end
                end
                @test diffusion ≈ -2.0 rtol = 1e-12
                @test source == 0
                @test scale[1] == scale[3] == 1
            end
        end
    end

    @testset "한쪽 면만 열린 칸" begin
        # U자 물길의 굽은 끝이 격자 면에 접한다 (칸 0.5 mm). 접하는 곳의 얇은 칸은 한 면만 열려서, 막지 않으면 40단계 안에 발산했다.
        channel = boundary_faces(read_step(joinpath(dirname(PIPE_STEP), "u_channel.step"); tolerance_m=5e-6))
        region = FluidRegion(channel, [FlowPort("in", channel, [5]; velocity=0.05, profile=:developed), FlowPort("out", channel, [2]; pressure=0.0)])
        settings = (nu=8.6e-7, density=992.0, reference_velocity=0.05, reference_length=0.004)
        simulation = InternalFlowSimulation(region, 5e-4; settings...)
        aperture = simulation.cuts.aperture
        open_faces(cell) = count(aperture[cell + shift * NuriFlow3D.unit_offset(d), d] > 0 for d in 1:3, shift in 0:1)
        counts = map(open_faces, NuriFlow3D.interior_cells(simulation.grid))
        @test count(==(1), counts) == 0
        @test count(>(1), counts) * 5e-4^3 ≈ pi * 0.002^2 * (0.084 + pi * 0.006) rtol = 0.3
        for _ in 1:50
            NuriFlow3D.step!(simulation)
        end
        @test maximum(abs, simulation.u) < 0.15

        # 3 → 2 → 1처럼 이어진 막다른 칸은 끝에서부터 모두 막힌다. 고리는 그대로 둔다.
        grid = NuriFlow3D.StaggeredGrid((0.0, 0.0, 0.0), 1.0, (4, 3, 3))
        chain = zeros((NuriFlow3D.array_size(grid)..., 3))
        chain[3:5, 3, 3, 1] .= 0.5
        @test all(==(0), NuriFlow3D.close_dead_ends!(chain, grid))
        loop = zeros((NuriFlow3D.array_size(grid)..., 3))
        loop[3, 2:3, 3, 1] .= 1.0
        loop[2:3, 3, 3, 2] .= 1.0
        loop[4, 2, 3, 1] = 0.5
        NuriFlow3D.close_dead_ends!(loop, grid)
        @test count(>(0), loop) == 4
        # 옥트리도 같은 규칙을 쓴다.
        octree = NuriFlow3D.InternalOctreeGrid(NuriFlow3D.internal_octree(region, 5e-4; cells_across=8), region)
        sides = [Set{Tuple{Int, Bool}}() for _ in octree.cells]
        for (f, (_, _, d)) in enumerate(octree.faces)
            octree.lower_cells[f] > 0 && push!(sides[octree.lower_cells[f]], (d, true))
            octree.upper_cells[f] > 0 && push!(sides[octree.upper_cells[f]], (d, false))
        end
        @test count(side -> length(side) == 1, sides) == 0
    end

    @testset "시간의 함수" begin
        sine = SineSignal(2.0, 0.5)
        @test sine(0.125) ≈ 1.5
        @test NuriFlow3D.factor_range(sine) == (0.5, 1.5)
        table = TableSignal([0.0, 1.0, 3.0], [1.0, 2.0, 0.0])
        @test table.([-1.0, 0.5, 2.0, 5.0]) ≈ [1.0, 1.5, 1.0, 0.0]
        repeating = TableSignal([0.0, 1.0, 2.0], [0.0, 1.0, 0.0]; repeat=true)
        @test repeating(2.5) ≈ 0.5
        @test NuriFlow3D.signal_period(repeating) == 2.0
        @test_throws ArgumentError TableSignal([0.0, 0.0], [1.0, 1.0])
    end

    @testset "비스듬한 포트와 벽의 힘" begin
        # 축이 (1, 1, 0) 방향인 네모 관 (한 변 10 mm, 길이 20 mm)
        side = 0.01
        turn(p) = ((p[1] - p[2]) / sqrt(2), (p[1] + p[2]) / sqrt(2), p[3])
        path = write_cube_stl(tempname() * ".stl", side)
        text = replace(read(path, String), r"vertex (\S+) (\S+) (\S+)" => function (line)
            x, y, z = parse.(Float64, split(line)[2:4])
            "vertex " * join(turn((2 * x, y, z)), " ")
        end)
        write(path, text)
        duct = boundary_faces(read_stl(path))
        axis = (1 / sqrt(2), 1 / sqrt(2), 0.0)
        port_face(sign) = findfirst(face -> sign * sum(face.direction .* axis) > 0.99, duct.faces)
        velocity = 5e-4
        ports = [FlowPort("in", duct, [port_face(-1)]; velocity=velocity, profile=:developed), FlowPort("out", duct, [port_face(1)]; pressure=0.0)]
        @test all(NuriFlow3D.is_slanted, ports)
        simulation = InternalFlowSimulation(FluidRegion(duct, ports), side / 10; nu=nu, density=density, reference_velocity=velocity, reference_length=side)
        @test run_until_steady!(simulation; end_time=400.0).steady
        flow_rate = velocity * side^2
        @test port_flow_rate(simulation, 1) ≈ flow_rate rtol = 1e-6
        @test port_flow_rate(simulation, 1) + port_flow_rate(simulation, 2) ≈ 0 atol = 1e-5 * flow_rate
        # 네모 관의 압력 기울기: f Re = 56.91 (지름 = 한 변), Δp = f Re μ U L/(2 a²)
        drop = 56.908 * density * nu * velocity * 2 * side / (2 * side^2)
        @test port_pressure(simulation, 1) - port_pressure(simulation, 2) ≈ drop rtol = 0.03
        force = wall_force(simulation, WallForceSampler(simulation))
        @test sum(force.friction .* axis) ≈ drop * side^2 rtol = 0.03
        @test NuriFlow3D.norm3(force.pressure) < 0.02 * drop * side^2
        @test_throws ArgumentError WallForceSampler(simulation, [port_face(1)])
        # 빠른 풀이는 pinv와 같다. 열이 겹치거나 점이 모자라면 pinv를 쓴다.
        full = [sin(3 * row * column) + (row == column) for row in 1:12, column in 1:5]
        repeated = [full[:, 1:4] full[:, 1]]
        for matrix in (full, repeated, full[1:3, :], [full[:, 1:4] zeros(12)])
            @test NuriFlow3D.first_coefficient_weights(matrix) ≈ NuriFlow3D.pinv(matrix; rtol=1e-6)[1, :] rtol = 1e-10
        end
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

        # 되풀이하는 흐름: 마지막 한 주기의 통계와 CSV 기록
        pulsating = case()
        pulsating["port"][1]["time_profile"] = table("type" => "sine", "frequency_hz" => 5.0, "amplitude" => 0.5)
        pulsating["time"] = table("end_time" => 0.4)
        pulsating["report"] = table("forces" => [table("name" => "pipe", "center" => [0.02, 0.0, 0.0])])
        pulsating["output"] = table("history" => tempname() * ".csv")
        result = run_flow3d(pulsating)
        report = Dict(result.report)
        @test result.run_status.time ≈ 0.4
        @test Dict(decision.name => decision.value for decision in result.decisions)["time.mode"] == "transient"
        drop = "pressure_drop_high_to_low_Pa"
        @test report["$(drop)_mean"] ≈ pressure_drop rtol = 0.02
        @test report["$(drop)_max"] - report["$(drop)_min"] ≈ pressure_drop rtol = 0.05
        lines = readlines(pulsating["output"]["history"])
        @test startswith(lines[1], "time_s,high_flow_rate_m3_s,high_pressure_Pa")
        @test length(lines) == result.run_status.steps + 2 # 제목과, 시각 0의 줄
        @test abs(report["pipe_moment_x_N_m"]) < 1e-3 * abs(report["pipe_force_x_N"]) * diameter

        # 잘못 쓴 표는 오류를 낸다.
        function broken(change!)
            params = case()
            change!(params)
            return params
        end
        for change! in (params -> params["domain"] = table("lower" => [0, 0, 0], "upper" => [1, 1, 1]),
                        params -> params["grid"]["type"] = "tetrahedra",
                        params -> params["grid"]["cells_across"] = 8,
                        params -> params["grid"]["levels"] = 2,
                        params -> params["time"]["mode"] = "frequency",
                        params -> params["port"][1]["time_profile"] = table("type" => "square"),
                        params -> params["port"][1]["time_profile"] = table("type" => "sine", "frequency_hz" => 1.0),
                        params -> params["port"][1]["time_profile"] = table("type" => "sine", "frequency_hz" => 0.0, "amplitude" => 1.0),
                        params -> params["port"][1]["time_profile"] = table("type" => "table", "times" => [0.0, 1.0], "factors" => [1.0]),
                        params -> params["port"][1]["time_profile"] = table("type" => "table", "times" => [0.0, 1.0], "factors" => [1.0, 2.0], "repeat" => true),
                        params -> begin
                            params["time"]["mode"] = "steady"
                            params["port"][1]["time_profile"] = table("type" => "sine", "frequency_hz" => 1.0, "amplitude" => 0.1)
                        end,
                        params -> params["output"] = table("history" => "history.csv"),
                        params -> params["report"]["forces"] = [table("name" => "f", "faces" => [2])],
                        params -> params["report"]["forces"] = [table("name" => "f", "axis" => 1)],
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
