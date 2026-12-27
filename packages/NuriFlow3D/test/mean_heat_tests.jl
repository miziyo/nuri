# 상수 온도 방향의 정상 잔차와 물리 시간 전진을 따로 검사한다.
@testset "닫힌 통의 정상 온도와 과도 열량" begin
    flow = NuriFlow3D
    mktempdir() do directory
        path = write_cube_stl(joinpath(directory, "box.stl"), 1.0)
        region = FluidRegion(boundary_faces(read_stl(path)), FlowPort[])
        function heated_box(condition)
            sim = InternalFlowSimulation(region, 0.125; nu=1e-5, density=1.2, reference_velocity=1.0,
                                         reference_length=1.0, turbulence=true)
            wall = HeatBoundary("wall", region.wall_region.numbers, condition)
            flow.add_buoyant_heat!(sim, [wall]; conductivity=0.026, specific_heat=1000.0,
                                     expansion=0.0, reference_temperature=300.0, initial_temperature=300.0)
            return sim
        end
        # 내부 전도는 칸끼리 상쇄된다. 닫힌 통 전체의 선형화한 벽 열량과 복사원을 직접 합한다.
        for radiating in (false, true)
            sim = heated_box(flow.FixedWallTemperature(310.0))
            heat = sim.heat
            mesh = flow.refresh_heat_mesh!(sim, heat)
            if radiating
                add_radiation!(sim; absorption=0.5, reradiates=false)
            end
            problem = flow.HeatProblem(mesh, heat.boundaries, heat.conductivity, heat.heat_capacity, heat.port_temperatures)
            sweep = flow.HeatSweep(mesh)
            dt = 0.01
            raw = copy(flow.heat_changes!(sweep, heat, problem, dt))
            corrected = flow.heat_changes!(sweep, heat, problem, dt; steady=true)
            radiation = zeros(length(corrected))
            flow.add_radiation_damping!(radiation, heat, heat.radiation)
            walls = sum(flow.wall_conductance(problem, patch) * corrected[mesh.owners[patch.cell]] for patch in mesh.patches)
            @test sum(sweep.force) ≈ walls + sum(radiation .* corrected)
            @test maximum(abs, corrected .- raw) > 0
            heat.time_shares[1] = 0.5
            @test copy(flow.heat_changes!(sweep, heat, problem, dt)) == flow.heat_changes!(sweep, heat, problem, dt; steady=true)
            heat.time_shares[1] = 1.0
            push!(mesh.port_faces, flow.HeatPortFace(1, 1, mesh.centers[1], 0.0))
            push!(heat.port_temperatures, 0.0)
            @test copy(flow.heat_changes!(sweep, heat, problem, dt)) == flow.heat_changes!(sweep, heat, problem, dt; steady=true)
        end
        # 벽 온도를 정하지 않은 통에는 정상 평균값을 결정할 조건이 없다.
        sim = heated_box(WallHeatFlux(10.0))
        heat = sim.heat
        problem = flow.HeatProblem(heat.mesh, heat.boundaries, heat.conductivity, heat.heat_capacity, heat.port_temperatures)
        sweep = flow.HeatSweep(heat.mesh)
        @test copy(flow.heat_changes!(sweep, heat, problem, 0.01)) == flow.heat_changes!(sweep, heat, problem, 0.01; steady=true)

        # 벽 온도를 정한 실제 과도 문제. 초기 열유입률과 저장 에너지의 시간 미분을 비교한다.
        sim = heated_box(flow.FixedWallTemperature(310.0))
        heat = sim.heat
        dt = 1e-7
        status = run_internal_transient!(sim; end_time=dt, largest_step=dt)
        @test status.steps == 1
        @test flow.current_march(sim) === nothing
        @test all(isone, heat.time_shares)
        initial = zeros(length(heat.temperature))
        power = sum(patch.area_m2 * first(flow.patch_heat(patch, heat.boundaries[patch.boundary].condition,
                    heat.conductivity, initial)) for patch in heat.mesh.patches)
        @test power > 0
        # 정상 풀이가 끝나면 과도 계산을 시작할 때 정상 전진기가 남아 있지 않아야 한다.
        other = heated_box(flow.FixedWallTemperature(310.0))
        run_until_steady!(other; end_time=dt, cfl=5.0, check_every=1)
        @test flow.current_march(other) === nothing
        start = copy(other.heat.temperature)
        run_internal_transient!(other; end_time=other.time + dt, largest_step=dt)
        @test flow.current_march(other) === nothing
        @test maximum(abs, other.heat.temperature .- start) < 1e-5
        @test heat.heat_capacity * sum(heat.volumes .* heat.temperature) / dt ≈ power rtol=1e-5
    end
end
