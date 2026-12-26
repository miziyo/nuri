# k-ω SST 난류 모형의 시험이다. 긴 비교는 benchmarks/long_openfoam_buoyant.jl과 long_openfoam_turbulent.jl에 있다.

@testset "k-ω SST" begin
    pipe = boundary_faces(read_step(joinpath(@__DIR__, "..", "..", "..", "examples", "step", "straight_pipe.step"); tolerance_m=5e-6))
    diameter, speed, reynolds = 0.01, 1.0, 1e5
    nu = speed * diameter / reynolds

    @testset "벽 옆의 식" begin
        # 점성층에서는 6ν/(0.075 d²), 로그 층에서는 u*/(0.3 κ d)
        @test NuriFlow3D.wall_frequency(0.0, 1e-3, nu) ≈ 80 * nu / 1e-6
        friction, distance = 0.05, 2e-3
        omega = NuriFlow3D.wall_frequency(friction, distance, nu)
        @test omega ≈ friction / (0.3 * 0.41 * distance) rtol = 0.01
        # 로그 층에서 ν_t = k/ω는 κ d u*이다.
        @test friction^2 / 0.3 / omega ≈ 0.41 * distance * friction rtol = 0.01
        # 경계층 안에서는 전단 응력 ν_t S가 0.31 k를 넘지 않고, 벽에서 멀면 ν_t = k/ω이다.
        k = 0.01
        @test 0.31 * k / NuriFlow3D.limited_strain(1e5, k, 100.0, 1e-3, nu) * 1e5 ≈ 0.31 * k rtol = 1e-3
        @test 0.31 * k / NuriFlow3D.limited_strain(1e2, k, 100.0, 1.0, nu) ≈ k / 100
    end

    @testset "얇은 경계층의 마찰 (Coles)" begin
        # 벽 법칙과 바깥쪽의 몫을 더한 속도에서 벽 법칙의 몫을 되찾는다. 경계층 두께는 안쪽 점 높이의 2~20배다.
        # 두께가 둘째 점의 1.3배보다 얇으면 같은 두 속도를 주는 두께가 둘이다. 두꺼운 쪽을 고르며, 마찰 속도의 차이는 2 % 안이다.
        friction, distance, outer = 2.5, 1.875e-3, 3.125e-3
        speed_at(y, thickness) = friction * (NuriFlow3D.wall_law(y * friction / 1.4e-5) + NuriFlow3D.wake_law(y / thickness))
        for (heights, tolerance) in ((2, 0.02), (2.5, 0.005), (4, 0.005), (20, 0.005))
            thickness = heights * distance
            speeds = speed_at(distance, thickness), speed_at(outer, thickness)
            share = NuriFlow3D.wall_law_share(speeds..., distance, outer, 1.4e-5)
            @test NuriFlow3D.friction_velocity(speeds[1] * share, distance, 1.4e-5) ≈ friction rtol = tolerance
        end
        # 바깥쪽이 벽 법칙보다 느리거나, 두 점이 점성층에 있으면 고치지 않는다.
        @test NuriFlow3D.wall_law_share(50.0, 51.0, distance, outer, 1.4e-5) == 1
        @test NuriFlow3D.wall_law_share(50.0, 49.0, distance, outer, 1.4e-5) == 1
        @test NuriFlow3D.wall_law_share(0.01, 0.02, distance, outer, 1.4e-5) == 1
    end

    region = FluidRegion(pipe, [FlowPort("in", pipe, [3]; velocity=speed, profile=:developed), FlowPort("out", pipe, [2]; pressure=0.0)])
    settings = (nu=nu, reference_velocity=speed, reference_length=diameter, turbulence=true, shear_stress_turbulence=true)
    simulation = InternalFlowSimulation(region, diameter / 10; settings...)

    @testset "곧은 관의 마찰 (Prandtl)" begin
        @test run_until_steady!(simulation; end_time=0.2).steady
        friction = NuriFlow3D.smooth_pipe_friction(reynolds)
        faces = simulation.openings[1].faces
        section(x) = NuriFlow3D.section_pressure(simulation, 1, x, faces)
        @test section(0.01) - section(0.035) ≈ friction * 2.5 * speed^2 / 2 rtol = 0.10
        model = simulation.turbulence
        @test all(cell -> model.k[cell] > 0 && model.frequency.omega[cell] > 0, model.free_cells)
        # 나가는 포트의 바깥 칸은 안쪽 칸의 지금 ω를 받는다. 안쪽 칸의 k가 방금 바뀌었어도 (ε은 아직 전의 값) 같다.
        changed = deepcopy(simulation)
        flow, frequency = changed.turbulence, changed.turbulence.frequency
        leaving = [(outer, inner) for (outer, inner, _, _) in flow.inlets[2] if inner in Set(flow.free_cells)]
        for (outer, inner) in leaving
            flow.k[inner] *= 2
            flow.k[outer] = flow.k[inner]
        end
        NuriFlow3D.update_frequency!(changed, flow, frequency)
        @test !isempty(leaving) && all(((outer, inner),) -> frequency.omega[outer] == frequency.omega[inner], leaving)
        @test all(cell -> model.epsilon[cell] ≈ 0.09 * model.k[cell] * model.frequency.omega[cell], model.free_cells)
        @test all(share -> 0 <= share <= 1, model.frequency.near_wall)
    end

    @testset "다른 격자로 옮기기" begin
        finer = InternalFlowSimulation(region, diameter / 12; settings...)
        start_from!(finer, simulation)
        model = finer.turbulence
        @test all(cell -> model.frequency.omega[cell] ≈ model.epsilon[cell] / (0.09 * model.k[cell]), model.free_cells)
        # 가장 가까운 칸의 ν_t를 옮기므로 가운데의 난류 점성이 비슷하다.
        @test maximum(model.eddy_viscosity) ≈ maximum(simulation.turbulence.eddy_viscosity) rtol = 0.2
        @test NuriFlow3D.turbulence_settings(finer).shear_stress_turbulence
    end

    @testset "케이스 파일, 시간에 따라 변하는 흐름" begin
        table(pairs...) = Dict{String, Any}(pairs...)
        shape = joinpath(@__DIR__, "..", "..", "..", "examples", "openfoam_tutorials", "shapes", "cavity.step")
        started(cfl) = run_flow3d(table("fluid" => table("viscosity" => 1e-5), "geometry" => table("step" => shape),
            "wall" => [table("faces" => ["flow.side.top"], "velocity" => [1.0, 0.0, 0.0])],
            "symmetry" => table("faces" => ["flow.start", "flow.end"]), "grid" => table("cell_size" => 0.0025),
            "turbulence" => table("model" => "k_omega_sst"),
            "time" => table("mode" => "transient", "initial" => "rest", "end_time" => 0.02, "cfl" => cfl)))
        long, short = started(0.5), started(0.1)
        @test long.simulation.turbulence.frequency !== nothing
        @test only(decision.value for decision in long.decisions if decision.name == "turbulence.model") == "k_omega_sst"
        # 확산을 되풀이해 풀므로 시간 단계를 바꿔도 답이 거의 같다.
        @test maximum(abs, long.simulation.u - short.simulation.u) < 0.03 * maximum(abs, short.simulation.u)
    end
end
