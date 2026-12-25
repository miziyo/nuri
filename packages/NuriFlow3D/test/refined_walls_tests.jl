# 벽 옆의 칸만 가늘게 나눈 격자 (`WallRefinement`). 굽은 관의 긴 비교는 benchmarks/long_wall_refinement.jl에 있다.
@testset "벽 옆만 나눈 격자" begin
    pipe = boundary_faces(read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "straight_pipe.step"); tolerance_m=5e-6))
    diameter, speed, nu = 0.01, 1.0, 1e-7
    region = FluidRegion(pipe, [FlowPort("in", pipe, [3]; velocity=speed, profile=:developed), FlowPort("out", pipe, [2]; pressure=0.0)])
    settings = (nu=nu, reference_velocity=speed, reference_length=diameter)
    refined_pipe(cells_across, refinement) = InternalFlowSimulation(region, diameter / cells_across; turbulence=true, refinement=refinement, settings...)

    simulation = refined_pipe(8, WallRefinement(; levels=2, layer_cells=1))
    levels = flow_levels(simulation)

    @testset "나눈 칸" begin
        @test [level.grid.h for level in levels] ≈ diameter / 8 .* [1, 1 / 2, 1 / 4]
        # 칸은 겹치지 않고 빠지지도 않는다.
        whole = InternalFlowSimulation(region, diameter / 8; turbulence=true, settings...)
        for point in ((0.02, 0.001, 0.0005), (0.02, 0.0, 0.0047), (0.03, -0.0043, 0.0011), (0.002, 0.0011, 0.0043))
            owners = count(levels) do level
                cell = CartesianIndex(ntuple(a -> floor(Int, (point[a] - level.grid.origin[a]) / level.grid.h) + 2, 3))
                checkbounds(Bool, level.refined.is_own, cell) && level.refined.is_own[cell]
            end
            @test owners == 1
        end
        @test sum(sum(level.refined.is_own) * level.grid.h^3 for level in levels) ≈ prod(whole.grid.dims) * whole.grid.h^3
        # 벽 옆은 가장 가는 칸, 포트 옆은 첫 단계의 칸이다. 관이 좁아서 가운데는 둘째 단계다.
        level_number(point) = findfirst(level -> level === NuriFlow3D.level_at(simulation, point), levels)
        @test level_number((0.02, 0.0, 0.0048)) == 3
        @test level_number((0.02, 0.0002, 0.0002)) == 2
        @test level_number((0.001, 0.0, 0.0048)) == 1
    end

    @testset "단계 사이의 값" begin
        # 벽이 없는 곳에서는 2차식인 속도와 1차식인 압력을 정확히 옮긴다.
        fields = [zeros(size(level.u)) for level in levels]
        pressures = [zeros(size(level.pressure)) for level in levels]
        velocity(x, d) = 1 + 30 * x[1] - 20 * x[2] + 2000 * x[2] * x[3] * (d == 1)
        pressure(x) = 3 - 40 * x[1] + 70 * x[3]
        for (level, u, p) in zip(levels, fields, pressures), cell in NuriFlow3D.interior_cells(level.grid)
            if level.refined.is_own[cell]
                p[cell] = pressure(NuriFlow3D.cell_center(level.grid, cell))
            end
            for d in 1:3
                if level.cuts.aperture[cell, d] > 0
                    u[cell, d] = velocity(NuriFlow3D.face_center(level.grid, cell, d), d)
                end
            end
        end
        expected = copy.(fields)
        # 옮겨 받는 자리를 지운다.
        for number in 1:2
            exchange = levels[number].refined.exchange
            fields[number][exchange.mean_velocity.targets] .= NaN
            fields[number + 1][exchange.halo_velocity.targets] .= NaN
        end
        NuriFlow3D.exchange_levels!(levels, fields, :mean_velocity, :halo_velocity)
        NuriFlow3D.exchange_levels!(levels, pressures, :mean_cells, :halo_pressure)
        @test all(field -> all(isfinite, field), fields)
        for number in 1:2
            fine, exchange = levels[number + 1], levels[number].refined.exchange
            indices, cells = CartesianIndices(fields[number + 1]), CartesianIndices(pressures[number + 1])
            far(point) = NuriFlow3D.wall_distance(region, point, 0.01) > 3.1 * levels[number].grid.h
            found, wanted = Float64[], Float64[]
            for target in exchange.halo_velocity.targets
                index = indices[target]
                if far(NuriFlow3D.face_center(fine.grid, CartesianIndex(index[1], index[2], index[3]), index[4]))
                    push!(found, fields[number + 1][target])
                    push!(wanted, expected[number + 1][target])
                end
            end
            if number == 2
                @test length(found) > 100
                @test found ≈ wanted rtol = 1e-6
            end
        end
        fine = levels[3]
        places = [NuriFlow3D.cell_center(fine.grid, CartesianIndices(fine.pressure)[target]) => target for target in levels[2].refined.exchange.halo_pressure.targets]
        filter!(place -> NuriFlow3D.wall_distance(region, first(place), 0.01) > 3 * levels[2].grid.h, places)
        @test length(places) > 100
        @test [pressures[3][target] for (_, target) in places] ≈ [pressure(point) for (point, _) in places] rtol = 1e-6
    end

    @testset "압력 식" begin
        # 투영한 속도는 모든 단계의 칸에서 나간 유량과 들어온 유량이 같다.
        for level in levels
            level.u_next .= level.u
        end
        for (position, cell) in enumerate(levels[3].cuts.faces[1])
            levels[3].u_next[cell, 1] += 0.1 * sin(position)
        end
        # 잘린 면의 평균 속도는 이웃 면의 속도도 읽으므로 (`face_flux!`) 투영을 되풀이해야 유량이 맞는다. 풀이에서는 걸음마다 한 번씩 맞춰 간다.
        for _ in 1:8
            NuriFlow3D.project_levels!(simulation, simulation.u_next)
        end
        source = simulation.poisson.source
        @test maximum(abs, source) < 1e-3 * speed * levels[3].grid.h^2
    end

    @testset "발산하기 시작하면 모든 단계를 처음 상태로" begin
        restarted = refined_pipe(8, WallRefinement(; levels=1, layer_cells=1))
        restarted.cfl = 2.0
        NuriFlow3D.start_march!(restarted)
        before = [deepcopy(NuriFlow3D.marched_fields(level)) for level in flow_levels(restarted)]
        for _ in 1:2
            step!(restarted)
        end
        NuriFlow3D.restart_march!(restarted)
        @test [NuriFlow3D.marched_fields(level) for level in flow_levels(restarted)] == before
        @test restarted.turbulence.march.cfl == 1.0
        # 가장 작은 시간 단계에서도 발산하면 끝낸다.
        @test_throws ErrorException NuriFlow3D.restart_march!(restarted)
    end

    @testset "곧은 관의 압력 강하" begin
        # 벽에 거의 다 막힌 가는 칸은 큰 시간 단계에서 흔들린다. 처음부터 작은 단계로 풀면 걸음이 3분의 1로 준다.
        status = run_until_steady!(simulation; end_time=1.0, steady_tolerance=1e-3, cfl=1.25)
        @test status.steady
        # 정상 판정은 가는 칸에서만 변하는 속도도 본다. 가는 단계는 한 걸음에 짧은 시간을 간다.
        before = [copy(velocity) for (velocity, _) in NuriFlow3D.marched_velocities(simulation)]
        @test NuriFlow3D.velocity_change_rate(simulation, before, 0.5) == 0
        before[end][first(levels[end].cuts.faces[1]), 1] += 1e-3
        @test NuriFlow3D.velocity_change_rate(simulation, before, 0.5) ≈ 1e-3 / (0.5 * levels[end].refined.time_share)
        @test port_flow_rate(simulation, 1) ≈ -port_flow_rate(simulation, 2) rtol = 1e-3
        uniform = InternalFlowSimulation(region, diameter / 16; turbulence=true, settings...)
        run_until_steady!(uniform; end_time=1.0, steady_tolerance=1e-3)
        @test port_pressure(simulation, 1) ≈ port_pressure(uniform, 1) rtol = 0.05
        @test velocity_at(simulation, (0.03, 0.0, 0.0))[1] ≈ velocity_at(uniform, (0.03, 0.0, 0.0))[1] rtol = 0.03
        # 벽이 받는 마찰은 매끈한 관의 식 (Prandtl)과 맞는다.
        length_m = 0.04
        reynolds = speed * diameter / nu
        expected = NuriFlow3D.smooth_pipe_friction(reynolds) / 4 * (speed^2 / 2) * pi * diameter * length_m
        friction = wall_force(simulation, WallForceSampler(simulation)).friction[1]
        @test friction ≈ expected rtol = 0.05
        # 모든 단계의 칸에서 들어온 유량과 나간 유량의 차이가 가장 가는 칸을 지나는 유량의 0.2 % 안이다.
        @test NuriFlow3D.max_divergence(simulation) * levels[end].grid.h / speed < 2e-3
        @test_throws ArgumentError step!(simulation)
    end

    @testset "온도" begin
        prandtl, specific_heat = 7.0, 4200.0
        conductivity = nu * simulation.density * specific_heat / prandtl
        solve(condition) = solve_internal_heat(simulation, [HeatBoundary("wall", [1], condition)]; conductivity=conductivity,
                                               specific_heat=specific_heat, port_temperatures=[300.0, nothing])
        # 벽과 들어오는 유체의 온도가 같으면 모든 칸이 그 온도다.
        same = solve(FixedWallTemperature(300.0))
        solved = [values[cells] for (values, cells) in zip(same.temperature.levels, simulation.poisson.cells)]
        @test reduce(vcat, solved) ≈ fill(300.0, sum(length, solved)) rtol = 1e-9

        hot = solve(FixedWallTemperature(310.0))
        @test abs(hot.balance_W) < 1e-3 * hot.wall_heat_W[1]
        @test size(hot.temperature) == size(simulation.pressure)
        # 벽 옆이 가장 가는 칸인 구간에서 누셀 수는 Gnielinski의 식과 맞는다 (균일 격자의 시험과 같은 한계).
        refined_part = [sample for sample in hot.wall if 0.015 < sample.center[1] < 0.025]
        heat = sum(sample.flux_W_m2 * sample.area_m2 for sample in refined_part)
        area = sum(sample.area_m2 for sample in refined_part)
        before = sum(sample.flux_W_m2 * sample.area_m2 for sample in hot.wall if sample.center[1] <= 0.015)
        bulk = 300 + (before + heat / 2) / (simulation.density * specific_heat * speed * pi * diameter^2 / 4)
        nusselt = heat / area * diameter / conductivity / (310 - bulk)
        share = NuriFlow3D.smooth_pipe_friction(speed * diameter / nu) / 8
        @test nusselt ≈ share * (speed * diameter / nu - 1000) * prandtl / (1 + 12.7 * sqrt(share) * (cbrt(prandtl)^2 - 1)) rtol = 0.05
        # 같은 열을 열유속으로 주면 벽 온도가 비슷하고, 바깥 대류가 아주 세면 벽 온도를 준 것과 같다.
        flux = solve(WallHeatFlux(hot.wall_heat_W[1] / (pi * diameter * 0.04)))
        @test flux.wall_temperatures_K[1][1] ≈ 310 atol = 0.3
        @test solve(WallConvection(1e9, 310.0)).wall_heat_W[1] ≈ hot.wall_heat_W[1] rtol = 1e-3

        # 관의 가운데에서 벽으로 갈수록 뜨겁다. 점마다 그 자리를 푸는 단계의 온도를 읽는다.
        line = [temperature_at(hot, (0.02, 0.0, height)) for height in (0.0, 0.0035, 0.0042, 0.0047)]
        @test line[1] ≈ 300 atol = 0.01
        @test issorted(line)
        @test line[end] - 300 > 0.2
        # 유량의 균형 오차와 2차 정확도의 대류 때문에 들어오는 온도보다 조금 낮은 칸이 있다 (벽과의 차이 10 K의 0.2 % 안).
        lowest, highest = extrema(filter(!isnan, reduce(vcat, vec.(hot.temperature.levels))))
        @test lowest > 300 - 0.02
        @test highest < 310
        path = write_flow_vtk(joinpath(mktempdir(), "hot.vtk"), hot)
        @test any(startswith("SCALARS temperature"), eachline(path))
        @test_throws ArgumentError NuriFlow3D.heat_cell_volumes(simulation)
    end

    @testset "단계 사이의 운동량" begin
        # 나눈 구간의 두 단면 사이에서 압력과 운동량이 줄어든 만큼이 벽 마찰이다. 단계마다 옆면의 마찰을 따로 세면 20 % 넘게 틀린다.
        function thrust(x_m)
            total = 0.0
            for level in levels, cell in findall(level.refined.is_own)
                h = level.grid.h
                in_cell = x_m - (level.grid.origin[1] + (cell[1] - 2) * h)
                if cell ∉ NuriFlow3D.interior_cells(level.grid) || in_cell < 0 || in_cell >= h
                    continue
                end
                ahead = cell + NuriFlow3D.unit_offset(1)
                shares = (level.cuts.aperture[cell, 1], level.cuts.aperture[ahead, 1])
                total += h^2 * sum(shares .* (level.u[cell, 1]^2, level.u[ahead, 1]^2) .+ shares .* level.pressure[cell]) / 2
            end
            return total
        end
        finest = levels[3]
        in_middle(cell) = 0.015 < NuriFlow3D.cell_center(finest.grid, cell)[1] < 0.025
        stress = [finest.turbulence.wall_stress[cell] for (cell, _, _) in finest.turbulence.wall_cells if in_middle(cell) && finest.turbulence.wall_distance[cell] < finest.grid.h]
        lost = thrust(0.0151) - thrust(0.0251)
        @test lost ≈ sum(stress) / length(stress) * pi * diameter * 0.01 rtol = 0.05
    end

    @testset "케이스 표" begin
        table(pairs...) = Dict{String, Any}(pairs...)
        case(changes...) = merge(table("fluid" => table("viscosity" => nu), "geometry" => table("step" => "straight_pipe.step"),
            "port" => Any[table("name" => "in", "faces" => [3], "type" => "inflow", "velocity" => speed), table("name" => "out", "faces" => [2], "type" => "pressure")],
            "grid" => table("type" => "uniform", "cell_size" => diameter / 8), "wall_refinement" => table("levels" => 1, "layer_cells" => 1),
            "time" => table("mode" => "steady", "end_time" => 0.01)), table(changes...))
        run_case(params) = run_flow3d(params; base_directory=joinpath(@__DIR__, "..", "..", "..", "examples", "step"))
        result = run_case(case())
        @test length(flow_levels(result.simulation)) == 2
        decisions = Dict(decision.name => decision.value for decision in result.decisions)
        @test decisions["wall_refinement.cells"] == sum(length, result.simulation.poisson.cells)
        # 온도를 함께 푼다. 부력이 있어도 된다.
        ports = deepcopy(case()["port"])
        ports[1]["temperature"] = 300.0
        fluid(changes...) = table("viscosity" => nu, "density" => 1000.0, "conductivity" => 0.6, "specific_heat" => 4200.0, changes...)
        hot_wall = Any[table("name" => "wall", "faces" => [1], "kind" => "temperature", "temperature" => 310.0)]
        hot = run_case(case("port" => ports, "fluid" => fluid(), "heat" => hot_wall))
        report = Dict(hot.report)
        @test report["wall_heat_W"] > 0
        @test 300 < report["out_temperature_K"] < 310
        buoyant = run_case(case("port" => ports, "fluid" => fluid("expansion" => 2e-4), "heat" => hot_wall))
        @test Dict(buoyant.report)["wall_heat_W"] > 0
        @test_throws ArgumentError run_case(case("grid" => table("type" => "octree")))
        @test_throws ArgumentError run_case(case("time" => table("mode" => "transient", "end_time" => 0.01)))
        @test_throws ArgumentError run_case(case("turbulence" => table("model" => "k_omega_sst")))
    end

    @testset "쓸 수 없는 설정" begin
        @test_throws ArgumentError WallRefinement(; levels=0)
        @test_throws ArgumentError InternalFlowSimulation(region, diameter / 8; refinement=WallRefinement(), settings...)
        @test_throws ArgumentError refined_pipe(8, WallRefinement(; levels=1, faces=[2]))
        zone = TiltedPorousZone((0.01, -0.005, -0.005), (0.02, 0.005, 0.005), (1e6, 1e6, 1e6))
        @test_throws "porous" NuriFlow3D.add_porosity!(simulation, [zone])
        case = Dict{String, Any}("wall_refinement" => Dict{String, Any}("level" => 1))
        @test_throws ArgumentError NuriFlow3D.wall_refinement_from_table(pipe, case["wall_refinement"])
        refinement = NuriFlow3D.wall_refinement_from_table(pipe, Dict{String, Any}("levels" => 3, "boxes" => [Dict("lower" => [0, 0, 0], "upper" => [1, 2, 3])]))
        @test refinement.levels == 3
        @test refinement.boxes == [((0.0, 0.0, 0.0), (1.0, 2.0, 3.0))]
    end
end
