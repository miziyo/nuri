# 내부 유동의 옥트리 시험: 균일 격자와 같은 답, 칸 크기가 바뀌는 관과 벽 압력, 폭으로 정한 칸 크기, 케이스 파일.
using NuriFlow3D: NuriGrid3D

const PIPE_TANK_STEP = joinpath(@__DIR__, "..", "..", "..", "examples", "step", "pipe_tank.step")

@testset "내부 유동의 옥트리" begin
    diameter = 0.01
    nu = 1e-6
    density = 1000.0
    velocity = 5 * nu / diameter
    settings = (nu=nu, density=density, reference_velocity=velocity, reference_length=diameter)
    pipe = boundary_faces(read_step(PIPE_STEP; tolerance_m=5e-6))
    outlet = FlowPort("out", pipe, [2]; pressure=2e-6)
    exact = 32 * density * nu * velocity * 0.04 / diameter^2

    @testset "모든 칸이 같은 크기이면 균일 격자와 같다" begin
        # 시간에 따라 변하는 유입으로 몇 단계를 풀어 시간 전진까지 비교한다.
        inlet = FlowPort("in", pipe, [3]; velocity=velocity, profile=:developed, time_factor=SineSignal(0.05, 0.5))
        region = FluidRegion(pipe, [inlet, outlet])
        uniform = InternalFlowSimulation(region, diameter / 6; settings...)
        octree = InternalOctreeSimulation(region, NuriGrid3D.Octree(uniform.grid.origin, uniform.grid.h, uniform.grid.dims); settings...)
        for _ in 1:20
            step = stable_time_step(uniform)
            step!(uniform; dt=step)
            step!(octree; dt=step)
        end
        difference = maximum(eachindex(octree.grid.faces)) do f
            _, cell, d = octree.grid.faces[f]
            abs(octree.u[f] - uniform.u[cell, d])
        end
        @test difference < 1e-4 * velocity
        drop(simulation) = port_pressure(simulation, 1) - port_pressure(simulation, 2)
        @test drop(octree) ≈ drop(uniform) rtol = 1e-4
        @test port_flow_rate(octree, 1) ≈ port_flow_rate(uniform, 1) rtol = 1e-4
        point = (0.021, 0.0012, -0.0007)
        @test collect(velocity_at(octree, point)) ≈ collect(velocity_at(uniform, point)) atol = 1e-4 * velocity
        @test pressure_at(octree, point) ≈ pressure_at(uniform, point) rtol = 1e-4
        forces = map(simulation -> wall_force(simulation, WallForceSampler(simulation)), (uniform, octree))
        @test forces[2].friction[1] ≈ forces[1].friction[1] rtol = 1e-4
    end

    @testset "길이 방향으로 칸 크기가 바뀌는 관" begin
        region = FluidRegion(pipe, [FlowPort("in", pipe, [3]; velocity=velocity, profile=:developed), outlet])
        h = diameter / 8
        base = NuriFlow3D.internal_flow_grid(region, h)
        tree = NuriGrid3D.Octree(base.origin, base.h, base.dims)
        refine_box!(tree, (0.02, -1.0, -1.0), (1.0, 1.0, 1.0); level=1)
        simulation = InternalOctreeSimulation(region, tree; settings...)
        @test run_until_steady!(simulation; end_time=400.0, steady_tolerance=1e-3).steady
        @test port_pressure(simulation, 1) - port_pressure(simulation, 2) ≈ exact rtol = 0.03
        flow_rate = velocity * pi * diameter^2 / 4
        @test port_flow_rate(simulation, 1) + port_flow_rate(simulation, 2) ≈ 0 atol = 1e-5 * flow_rate
        @test wall_force(simulation, WallForceSampler(simulation)).friction[1] ≈ exact * pi * diameter^2 / 4 rtol = 0.05
        # 압력 보정은 옛 보간 값을 읽지 않고 새로 채운다.
        velocities = copy(simulation.u)
        velocities[(length(simulation.grid.faces) + 1):end] .= NaN
        NuriFlow3D.project_internal!(simulation, velocities)
        @test all(isfinite, velocities)
    end

    @testset "폭으로 정한 칸 크기" begin
        tank = boundary_faces(read_step(PIPE_TANK_STEP; tolerance_m=5e-6))
        region = FluidRegion(tank, [FlowPort("in", tank, [7]; velocity=0.0025), FlowPort("out", tank, [6]; pressure=0.0)])
        # 관 지름 4 mm와 통 지름 16 mm에 칸이 8개씩 놓인다.
        tree = internal_octree(region, 0.5e-3; cells_across=8)
        function size_at(x, y)
            holds(key) = all(abs.((x, y, 1e-6) .- NuriGrid3D.cell_center(tree, key)) .<= NuriGrid3D.cell_size(tree, key) / 2)
            return NuriGrid3D.cell_size(tree, first(Iterators.filter(holds, tree.leaves)))
        end
        @test size_at(0.0061, 0.0) ≈ 0.5e-3
        @test size_at(0.0131, 0.0) ≈ 0.5e-3      # 관이 통으로 열리는 자리
        @test size_at(0.0201, 0.0) ≈ 2e-3
        @test size_at(0.0201, 0.0078) ≈ 2e-3
        copy_of_tree = deepcopy(tree)
        NuriGrid3D.balance!(copy_of_tree)
        @test copy_of_tree.leaves == tree.leaves
        # 폭이 고른 관은 모두 같은 크기의 칸이다.
        plain = internal_octree(FluidRegion(pipe, [FlowPort("in", pipe, [3]; velocity=velocity), outlet]), diameter / 8; cells_across=8)
        @test all(key -> key.level == 0, plain.leaves)
        @test_throws ArgumentError internal_octree(region, 0.0)
        @test_throws ArgumentError internal_octree(region, 1e-3; buffer_cells=1)
    end

    @testset "비스듬한 포트" begin
        # 정육면체를 z축으로 30° 돌린 형상. 마주 보는 두 면이 격자에 비스듬한 포트다.
        cube = boundary_faces(read_stl(write_cube_stl(tempname() * ".stl", 0.01; turn=pi / 6)))
        toward = (cos(pi / 6), sin(pi / 6), 0.0)
        face(sign) = findfirst(face -> sum(face.direction .* toward) * sign > 0.99, cube.faces)
        region = FluidRegion(cube, [FlowPort("in", cube, [face(-1)]; velocity=velocity, profile=:developed), FlowPort("out", cube, [face(1)]; pressure=2e-6)])
        uniform = InternalFlowSimulation(region, diameter / 8; settings...)
        octree = InternalOctreeSimulation(region, NuriGrid3D.Octree(uniform.grid.origin, uniform.grid.h, uniform.grid.dims); settings...)
        for _ in 1:40
            step = stable_time_step(uniform)
            step!(uniform; dt=step)
            step!(octree; dt=step)
        end
        drops = map(simulation -> port_pressure(simulation, 1) - port_pressure(simulation, 2), (uniform, octree))
        @test drops[2] ≈ drops[1] rtol = 1e-3
        rates = map(simulation -> port_flow_rate(simulation, 2), (uniform, octree))
        @test rates[1] ≈ -velocity * diameter^2 rtol = 0.02
        @test rates[2] ≈ rates[1] rtol = 1e-4
        forces = map(simulation -> wall_force(simulation, WallForceSampler(simulation)).friction[1], (uniform, octree))
        @test forces[2] ≈ forces[1] rtol = 1e-3

        # 폭으로 정한 칸: 포트 둘레는 모두 같은 크기다. 섞이면 오류를 낸다.
        tree = internal_octree(region, diameter / 16; cells_across=8)
        @test InternalOctreeSimulation(region, tree; settings...) isa InternalOctreeSimulation
        refine_box!(tree, (-1.0, -1.0, -1.0), (1.0, 1.0, 0.004); level=2)
        NuriGrid3D.balance!(tree)
        @test_throws ArgumentError InternalOctreeSimulation(region, tree; settings...)
    end

    @testset "풀이 결과로 칸 나누기" begin
        tank = boundary_faces(read_step(PIPE_TANK_STEP; tolerance_m=5e-6))
        region = FluidRegion(tank, [FlowPort("in", tank, [7]; velocity=0.025, profile=:developed), FlowPort("out", tank, [6]; pressure=0.0)])
        build(; options...) = InternalOctreeSimulation(region, internal_octree(region, 0.8e-3; cells_across=5, options...);
                                                       nu=nu, density=density, reference_velocity=0.025, reference_length=0.004)
        coarse = build()
        foreach(_ -> step!(coarse), 1:200)
        chosen = cells_to_refine(coarse, 5)
        @test !isempty(chosen)
        # 고른 칸은 제트가 지나는 통 안에 있다.
        @test all(key -> 0.011 < NuriGrid3D.cell_center(coarse.grid.tree, key)[1] < 0.029, chosen)
        finer = NuriFlow3D.start_from!(build(; more=chosen), coarse)
        @test count(finer.grid.active_cells) > count(coarse.grid.active_cells)
        @test all(key -> key ∉ finer.grid.tree.leaves, chosen)
        @test velocity_at(finer, (0.006, 0.0, 0.0))[1] ≈ velocity_at(coarse, (0.006, 0.0, 0.0))[1] rtol = 0.01
        @test port_pressure(finer, 1) ≈ port_pressure(coarse, 1) rtol = 0.05
        result = solve_refined_octree(build(), 0.8e-3; cells_across=5, end_time=0.5, steady_tolerance=1e-2)
        @test result.cell_counts[end] == count(result.simulation.grid.active_cells) > result.cell_counts[1]
        stopped = solve_refined_octree(build(), 0.8e-3; cells_across=5, end_time=0.5, cell_limit=result.cell_counts[1])
        @test length(stopped.cell_counts) == 1
        @test stopped.complete == isempty(cells_to_refine(stopped.simulation, 5))
        finest = NuriGrid3D.OctreeKey(maximum(key -> key.level, coarse.grid.tree.leaves), 0, 0, 0)
        @test_throws ArgumentError internal_octree(region, 0.8e-3; cells_across=5, more=[finest])
    end

    @testset "정상 흐름에 더 빨리 닿기" begin
        tank = boundary_faces(read_step(PIPE_TANK_STEP; tolerance_m=2e-5))
        region = FluidRegion(tank, [FlowPort("in", tank, [7]; velocity=0.0025, profile=:developed), FlowPort("out", tank, [6]; pressure=0.0)])
        build(; options...) = InternalOctreeSimulation(region, internal_octree(region, 1e-3; cells_across=4, options...);
                                                       nu=nu, density=density, reference_velocity=0.0025, reference_length=0.004)
        plain, fast = build(), build()
        slow_status = run_until_steady!(plain; end_time=200.0, steady_tolerance=1e-5, cfl=0.5, accelerate=false)
        fast_status = run_until_steady!(fast; end_time=200.0, steady_tolerance=1e-5)
        @test slow_status.steady && fast_status.steady
        @test fast_status.steps < slow_status.steps / 3
        @test fast.cfl == 0.5
        # 이미 가속해서 정상이 된 해에서 다시 시작해도, 섞지 않고 전진하는 확인을 거친다.
        start_time = fast.time
        @test run_until_steady!(fast; end_time=200.0, steady_tolerance=1e-5).steady
        @test fast.time - start_time > 0.004^2 / (100 * nu)
        @test port_pressure(fast, 1) - port_pressure(fast, 2) ≈ port_pressure(plain, 1) - port_pressure(plain, 2) rtol = 1e-3
        @test maximum(abs, fast.u .- plain.u) < 1e-3 * 0.0025
        @test NuriFlow3D.max_divergence(fast) < 1e-3 * 0.0025 / 0.004

        # 앞 격자에서 잰 벽 거리를 다시 써도 격자가 같다.
        keys = NuriFlow3D.octree_key.(plain.grid.cells[plain.grid.active_cells])
        coarsest = minimum(key -> key.level, keys)
        more = first(filter(key -> key.level == coarsest, keys), 5)
        tree = internal_octree(region, 1e-3; cells_across=4, more=more)
        fresh = NuriFlow3D.InternalOctreeGrid(tree, region)
        reused = NuriFlow3D.InternalOctreeGrid(tree, region; previous=plain.grid)
        @test length(fresh.cells) > length(plain.grid.cells)
        @test reused.faces == fresh.faces && reused.aperture == fresh.aperture && reused.friction == fresh.friction
    end

    @testset "칸 크기가 바뀌는 자리의 벽 압력" begin
        # 통 벽의 바깥 가장자리에서는 벽 조각이 있는 칸이 안쪽 칸보다 크다. 그래도 고른 압력을 그대로 읽는다 (작업 122).
        tank = boundary_faces(read_step(PIPE_TANK_STEP; tolerance_m=2e-5))
        region = FluidRegion(tank, [FlowPort("in", tank, [7]; velocity=0.025), FlowPort("out", tank, [6]; pressure=0.0)])
        simulation = InternalOctreeSimulation(region, internal_octree(region, 1e-3; cells_across=4, buffer_cells=2);
                                              nu=nu, density=density, reference_velocity=0.025, reference_length=0.004)
        sampler = WallForceSampler(simulation)
        weight_error(patch) = abs(sum(last, patch.pressure_weights; init=0.0) - 1)
        @test maximum(weight_error, sampler.patches) < 1e-6
        simulation.pressure .= 1.0
        @test maximum(abs, wall_force(simulation, sampler).pressure) < 1e-12
    end

    @testset "케이스 파일" begin
        table(pairs...) = Dict{String, Any}(pairs...)
        path = tempname() * ".vtk"
        params = table("fluid" => table("viscosity" => nu, "density" => density), "geometry" => table("step" => PIPE_TANK_STEP),
            "port" => Any[table("name" => "in", "faces" => [7], "type" => "inflow", "velocity" => 0.0025),
                          table("name" => "out", "faces" => [6], "type" => "outflow")],
            "grid" => table("type" => "octree", "cell_size" => 0.8e-3, "cells_across" => 5), "time" => table("end_time" => 0.1),
            "report" => table("probes" => Any[table("name" => "middle", "point" => [0.02, 0.0, 0.0])], "forces" => Any[table("name" => "all")]),
            "output" => table("vtk" => path))
        result = run_flow3d(params)
        report = Dict(result.report)
        @test report["in_flow_rate_m3_s"] ≈ 0.0025 * pi * 0.004^2 / 4 rtol = 0.01
        @test report["pressure_drop_in_to_out_Pa"] > 0
        @test report["middle_ux"] > 0
        chosen = Dict(decision.name => decision.value for decision in result.decisions)
        cells = chosen["grid.cells"]
        @test chosen["grid.buffer_cells"] == 4
        @test chosen["grid.flow_refinement"]
        @test "grid.refinement_rounds" in keys(chosen)
        params["time"]["mode"] = "transient"
        params["grid"]["flow_refinement"] = true
        @test_throws ArgumentError run_flow3d(params)
        @test occursin("Grid: octree, $(cells) cells, h = 0.0008 … ", flow3d_summary(result))
        lines = readlines(path)
        @test "CELLS $(cells) $(9 * cells)" in lines
        @test "CELL_DATA $(cells)" in lines

        # 균일 격자의 칸이 너무 많을 때만 옥트리를 고른다.
        choose(extent; grid=table()) = NuriFlow3D.internal_grid_type(grid, 0.01, extent, NuriFlow3D.NuriCore.DecisionLog())
        @test choose((0.04, 0.01, 0.01)) == "uniform"
        @test choose((0.4, 0.4, 0.4)) == "octree"
        @test choose((0.4, 0.4, 0.4); grid=table("type" => "uniform")) == "uniform"
    end
end
