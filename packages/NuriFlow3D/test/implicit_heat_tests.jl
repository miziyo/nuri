# 난류와 온도의 정상 해를 함께 찾는 음해 전진 (`HeatSweep`)
@testset "난류와 온도의 음해 전진" begin
    pipe = boundary_faces(read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "straight_pipe.step"); tolerance_m=5e-6))
    diameter, speed, nu = 0.01, 1.0, 1e-7
    region = FluidRegion(pipe, [FlowPort("in", pipe, [3]; velocity=speed), FlowPort("out", pipe, [2]; pressure=0.0)])
    wall = only(region.wall_region.numbers)
    # 뜨거운 벽 (40 K 더 뜨겁다)의 관. 부력이 흐름을 바꾸게 중력을 관과 직각으로 둔다.
    function heated_pipe(condition; region=region, settings...)
        simulation = InternalFlowSimulation(region, diameter / 8; nu=nu, density=1000.0, reference_velocity=speed, reference_length=diameter, turbulence=true, settings...)
        return NuriFlow3D.add_buoyant_heat!(simulation, [HeatBoundary("wall", [wall], condition)]; conductivity=0.6, specific_heat=4000.0, expansion=0.02, reference_temperature=300.0,
                                 initial_temperature=300.0, port_temperatures=[300.0, nothing])
    end
    conditions = ["온도를 정한 벽" => NuriFlow3D.FixedWallTemperature(340.0), "열유속을 정한 벽" => WallHeatFlux(2e5),
                  "바깥 유체에 닿은 벽" => WallConvection(5e3, 340.0)]

    @testset "이웃과 함께 푸는 식" begin
        simulation = heated_pipe(last(first(conditions)))
        mesh = simulation.heat.mesh
        sweep = NuriFlow3D.HeatSweep(mesh)
        kept = [cell for (cell, owner) in enumerate(mesh.owners) if owner == cell]
        @test length(kept) < length(mesh.owners)
        rows(cell) = sweep.start[cell]:(sweep.start[cell + 1] - 1)
        @test all(cell -> allunique(sweep.neighbors[rows(cell)]) && cell ∉ sweep.neighbors[rows(cell)], kept)
        @test all(cell -> isempty(rows(cell)), setdiff(eachindex(mesh.owners), kept))
        for (face, (lower_slot, upper_slot)) in zip(mesh.faces, sweep.slots)
            if lower_slot > 0
                @test sweep.neighbors[lower_slot] == mesh.owners[face.upper] && sweep.neighbors[upper_slot] == mesh.owners[face.lower]
            end
        end
        sweep.couplings .= 1.0
        sweep.diagonal .= 100.0
        sweep.force .= eachindex(mesh.owners)
        change = NuriFlow3D.solve_heat_changes!(sweep, mesh.owners)
        @test all(cell -> isapprox(100 * change[cell] - sum(change[sweep.neighbors[rows(cell)]]), cell; rtol=1e-3), kept)
        @test all(cell -> change[cell] == 0, setdiff(eachindex(mesh.owners), kept))
    end

    @testset "앞의 풀이에서도 정상인 해: $(name)" for (name, condition) in conditions
        simulation = heated_pipe(condition)
        status = run_until_steady!(simulation; end_time=1.0, steady_tolerance=1e-5)
        @test status.steady
        @test status.steps < 1000
        solution = NuriFlow3D.buoyant_solution(simulation)
        @test only(solution.wall_heat_W) > 0
        @test abs(solution.balance_W) < 0.005 * only(solution.wall_heat_W)
        # 음해 전진을 끄고 전처럼 전진해도 변하지 않아야 한다.
        before, warmth_before = copy(simulation.u), copy(simulation.heat.temperature)
        for _ in 1:40
            step!(simulation)
        end
        @test maximum(abs, simulation.u .- before) < 1e-3 * speed
        @test maximum(abs, simulation.heat.temperature .- warmth_before) < 1e-3 * maximum(warmth_before)
    end

    @testset "처음 상태로 돌아가기" begin
        simulation = heated_pipe(last(first(conditions)))
        simulation.cfl = 5.0
        NuriFlow3D.start_march!(simulation)
        before = deepcopy(NuriFlow3D.marched_fields(simulation))
        for _ in 1:3
            step!(simulation)
        end
        @test maximum(simulation.heat.temperature) > 1
        NuriFlow3D.restart_march!(simulation)
        @test NuriFlow3D.marched_fields(simulation) == before
        @test maximum(abs, simulation.heat.temperature) == maximum(abs, simulation.heat.warmth) == 0
    end

    @testset "변화율이 천천히 줄 때" begin
        simulation = heated_pipe(last(first(conditions)))
        simulation.cfl = 5.0
        NuriFlow3D.start_march!(simulation)
        slow(residual, count) = [NuriFlow3D.slow_march!(simulation, residual) for _ in 1:count]
        @test !any(slow(1.0, 100))
        @test slow(1.0, 1) == [true]
        # 섞어도 줄지 않으면 같은 횟수만큼 쉬고 다시 섞는다.
        mixer = NuriFlow3D.SteadyMixer(simulation)
        mixes(residual, count) = [NuriFlow3D.keeps_mixing!(mixer, simulation, residual) for _ in 1:count]
        count = NuriFlow3D.STALLED_MIXES
        @test all(mixes(1.0, count))
        @test !any(mixes(1.0, count + 1))
        @test all(mixes(1.0, count))
        @test !any(mixes(1.0, 1))
        @test all(mixes(0.8, 1))
    end

    @testset "벽 옆을 나눈 격자" begin
        # 8칸에서 벽 옆만 한 번 나눈 답을, 단면을 고르게 16칸으로 나눈 답과 견준다. 고른 답은 오래 걸려서 (약 3분) 값으로 적었다:
        # 나눈 구간의 벽 열 (W), 높이 −3~3 mm의 옆 속도 (m/s), 높이마다의 온도 (K).
        # 포트 옆은 나누지 않으므로 나눈 구간의 벽만 견준다. 들어오는 흐름은 이미 발달한 것으로 둔다.
        temperature = last(first(conditions))
        developed = FluidRegion(pipe, [FlowPort("in", pipe, [3]; velocity=speed, profile=:developed), FlowPort("out", pipe, [2]; pressure=0.0)])
        uniform_heat = 285.78
        uniform_speeds = [-0.0019846, -0.0022841, -0.0024727, -0.0025368, -0.0026124, -0.0027751, -0.0028182]
        uniform_levels = [-0.0045 => 303.353, -0.003 => 300.107, 0.0 => 300.000, 0.003 => 300.117, 0.0045 => 303.449]
        simulation = heated_pipe(temperature; region=developed, refinement=WallRefinement(; levels=1, layer_cells=1))
        levels = flow_levels(simulation)
        @test length(levels) == 2
        @test length(simulation.heat.temperature) == sum(length, simulation.poisson.cells)
        status = run_until_steady!(simulation; end_time=1.0, steady_tolerance=1e-3)
        @test status.steady
        solution = NuriFlow3D.buoyant_solution(simulation)
        @test abs(solution.balance_W) < 0.005 * only(solution.wall_heat_W)
        middle_heat = sum(sample.flux_W_m2 * sample.area_m2 for sample in solution.wall if 0.01 < sample.center[1] < 0.03)
        @test middle_heat ≈ uniform_heat rtol = 0.05
        # 부력이 만든 옆 흐름 (z 방향)과 온도도 같다.
        speeds = [velocity_at(simulation, (0.025, 0.0, height))[3] for height in -0.003:0.001:0.003]
        @test maximum(abs, speeds .- uniform_speeds) < 0.15 * maximum(abs, uniform_speeds)
        @test all(pair -> abs(temperature_at(solution, (0.025, 0.0, pair.first)) - pair.second) < 0.03 * 40, uniform_levels)
        # 부력은 단계가 만나는 면에서도 양쪽 칸의 온도를 읽는다.
        finer = levels[2]
        @test all(cell -> isfinite(finer.heat.warmth[cell]), eachindex(finer.heat.warmth))
        @test extrema(finer.heat.warmth)[2] <= maximum(simulation.heat.temperature) + 1e-9
        # 모든 단계가 처음 상태로 돌아간다.
        NuriFlow3D.start_march!(simulation)
        @test length(NuriFlow3D.marched_fields(finer)) == length(NuriFlow3D.marched_fields(simulation)) - 1
    end
end
