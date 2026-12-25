# 부력이 있는 내부 유동 시험: 자연 대류의 해석 자료, 벽의 자연 대류 식, 면의 일부에만 주는 벽 조건, 케이스 파일.
@testset "부력이 있는 내부 유동" begin
    root = normpath(joinpath(@__DIR__, "..", "..", ".."))
    table(pairs...) = Dict{String, Any}(pairs...)
    diffusivity(simulation) = simulation.heat.conductivity / simulation.heat.heat_capacity

    @testset "삼각형 자르기" begin
        triangle = ((0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (0.0, 2.0, 0.0))
        area_vector(t) = NuriFlow3D.scale3(NuriFlow3D.cross3(NuriFlow3D.sub3(t[2], t[1]), NuriFlow3D.sub3(t[3], t[1])), 0.5)
        for turn in 0:2, (axis, level) in ((1, 0.7), (1, 1.4), (2, 0.5))
            turned = Tuple(triangle[mod1(k + turn, 3)] for k in 1:3)
            parts = NuriFlow3D.cut_triangle(turned, axis, level)
            @test length(parts) == 3
            @test all(sum(area_vector(part)[d] for part in parts) ≈ (0.0, 0.0, 2.0)[d] for d in 1:3)
            @test all(part -> all(>=(level - 1e-12), getindex.(part, axis)) || all(<=(level + 1e-12), getindex.(part, axis)), parts)
        end
        # 꼭짓점을 지나는 평면은 둘로 나누고, 닿기만 하는 평면은 나누지 않는다.
        kite = ((0.0, 0.0, 0.0), (1.0, -1.0, 0.0), (1.0, 1.0, 0.0))
        @test length(NuriFlow3D.cut_triangle(kite, 2, 0.0)) == 2
        @test NuriFlow3D.cut_triangle(triangle, 1, 2.0) == [triangle]
    end

    # 한 변 100 mm의 정사각형 통, Pr 0.71, Ra = g β ΔT L³/(ν α)
    cavity(rayleigh; changes...) = begin
        nu, length_m, expansion, gravity = 1e-5, 0.1, 1e-3, 10.0
        alpha = nu / 0.71
        difference = rayleigh * nu * alpha / (gravity * expansion * length_m^3)
        wall(name, face, level) = table("name" => name, "faces" => ["flow.side.$(face)"], "kind" => "temperature", "temperature" => 300 + level)
        merge(table("fluid" => table("viscosity" => nu, "density" => 1.0, "conductivity" => alpha, "specific_heat" => 1.0, "expansion" => expansion),
                    "geometry" => table("step" => "examples/openfoam_tutorials/shapes/cavity.step"),
                    "symmetry" => table("faces" => ["flow.start", "flow.end"]),
                    "temperature" => table("gravity" => [0.0, -gravity, 0.0]),
                    "heat" => Any[wall("hot", "left", difference / 2), wall("cold", "right", -difference / 2)],
                    "grid" => table("cell_size" => length_m / 40), "turbulence" => table("model" => "none"),
                    "time" => table("end_time" => 3000.0)), table((String(key) => value for (key, value) in changes)...))
    end

    @testset "옆벽을 데운 정사각형 통 (de Vahl Davis 1983)" begin
        result = run_flow3d(cavity(1e4); base_directory=root)
        report = Dict(result.report)
        heat = result.simulation.heat
        conduction = heat.conductivity * 2 * maximum(boundary -> abs(boundary.condition.temperature_K), heat.boundaries) * 0.0025
        @test result.run_status.steady
        @test report["hot_heat_W"] / conduction ≈ 2.243 rtol = 0.03
        @test report["cold_heat_W"] ≈ -report["hot_heat_W"] rtol = 0.01
        # 가운데 가로선에서 위로 가는 속도의 최댓값 (α/L 단위): 19.617
        @test maximum(abs, result.simulation.u[:, :, :, 2]) * 0.1 / diffusivity(result.simulation) ≈ 19.617 rtol = 0.05
    end

    @testset "벽의 자연 대류 식" begin
        # OpenFOAM 튜토리얼 hotRoom의 방
        wall(name, face, level) = table("name" => name, "faces" => ["room.side.$(face)"], "kind" => "temperature", "temperature" => level)
        params = table("fluid" => table("viscosity" => 1e-5, "density" => 1.0, "conductivity" => 1e-5 / 0.7, "specific_heat" => 1.0, "expansion" => 3e-3),
                       "geometry" => table("step" => "examples/openfoam_tutorials/shapes/hot_room.step"), "temperature" => table("gravity" => [0.0, -9.81, 0.0]),
                       "heat" => Any[merge(wall("heater", "bottom", 600.0), table("within" => [[4.5, -0.1, 4.5], [5.5, 0.1, 5.5]])),
                                     wall("floor", "bottom", 300.0), wall("ceiling", "top", 300.0)],
                       "grid" => table("cell_size" => 1.0))
        plan = NuriFlow3D.plan_internal_flow(params; base_directory=root)
        make(boundaries) = begin
            simulation = InternalFlowSimulation(plan.region, 1.0; turbulence=true, nu=plan.nu, density=plan.density,
                                                reference_velocity=plan.reference_velocity, reference_length=plan.length_scale)
            NuriFlow3D.add_buoyant_heat!(simulation, boundaries; conductivity=plan.heat.conductivity, specific_heat=plan.heat.specific_heat, expansion=3e-3,
                                         reference_temperature=300.0, initial_temperature=300.0, gravity=(0.0, -9.81, 0.0))
        end
        simulation = make(plan.heat.boundaries)
        patches = simulation.heat.mesh.patches
        # 세운 벽의 식이 읽는 높이는 중력 방향으로 잰다. 바닥과 천장에는 높이가 없다. 중력을 옆으로 돌리면 바닥이 길이 10 m의 세운 벽이 된다.
        # 데운 자리는 상자 안의 1 m만 센다.
        @test simulation.heat.wall_heights == fill(Inf, length(patches))
        heights = NuriFlow3D.wall_heights(simulation, plan.heat.boundaries, (-9.81, 0.0, 0.0))
        @test [unique(round.(heights[[patch.boundary == number for patch in patches]]; digits=9)) for number in 1:3] == [[1.0], [10.0], [10.0]]
        # 중력이 아주 조금 기울어도 길이는 바닥의 길이다. 0에 가까워지면 열이 끝없이 커진다.
        tilted = NuriFlow3D.wall_heights(simulation, plan.heat.boundaries, (-1e-6, -9.81, 0.0))
        @test all(≈(10.0), tilted[[patch.boundary == 2 for patch in patches]])
        area(number) = sum(patch.area_m2 for patch in patches if patch.boundary == number)
        # 상자가 칸이나 삼각형의 경계와 맞지 않아도 넓이가 정확하다.
        @test [area(1), area(2), area(3)] ≈ [1.0, 99.0, 100.0]
        solution = NuriFlow3D.buoyant_solution(simulation)
        # 위를 보는 뜨거운 바닥: Nu = 0.15 Ra^(1/3)
        per_length = cbrt(9.81 * 3e-3 * 300 / (1e-5 * diffusivity(simulation)))
        @test solution.wall_heat_W[1] ≈ 0.15 * per_length * plan.heat.conductivity * 300 rtol = 1e-6
        # 같은 열유속을 정하면 같은 벽 온도가 나온다.
        face = plan.heat.boundaries[1].faces
        heated = make([HeatBoundary("heater", face, WallHeatFlux(solution.wall_heat_W[1]), plan.heat.boundaries[1].within)])
        @test all(≈(600.0; atol=0.5), NuriFlow3D.buoyant_solution(heated).wall_temperatures_K[1])
        # 아래를 보는 뜨거운 벽에서는 뜨거운 유체가 머물러 자연 대류가 없다. 세운 벽은 Churchill과 Chu의 식이다.
        film(normal, excess) = begin
            patch = NuriFlow3D.HeatWallPatch(1, 1, patches[1].cell, patches[1].center, normal, 1.0, 1.0, Pair{Int, Float64}[], 1.0)
            NuriFlow3D.natural_film(simulation, simulation.heat, patch, simulation.heat.samples[1], FixedWallTemperature(excess), 1.0)
        end
        @test film((0.0, 1.0, 0.0), 300.0) == 1.0
        @test film((0.0, 1.0, 0.0), -300.0) ≈ 1 / (0.15 * per_length)
        @test film((1.0, 0.0, 0.0), 300.0) ≈ 1 / (0.105 * per_length) rtol = 0.01
        @test film((1.0, 0.0, 0.0), 0.0) == 1.0
        # 높이까지 보는 식: Pr 0.7, 높이 0.2 m, Ra 1e7에서 Churchill과 Chu의 √Nu = 0.825 + 0.387 Ra^(1/6)/[1 + (0.492/Pr)^(9/16)]^(8/27)
        nusselt = (0.825 + 0.387 * 1e7^(1 / 6) / (1 + (0.492 / 0.7)^(9 / 16))^(8 / 27))^2
        @test NuriFlow3D.upright_conductance(0.7, 1e7 / 0.2^3, 0.2) * 0.2 ≈ nusselt
        @test NuriFlow3D.upright_conductance(0.7, 0.0, 0.2) == 0.0
        # 읽은 점이 데워진 층 안에 있으면 식의 온도 차이는 층 밖과의 차이다. 벽 300 K 위, 읽은 점 60 K 위, 층 밖 0 K 위:
        # 열 0.105 k (R 300)^(1/3) 300을 온도 차이 240 K가 나르므로 막은 0.8배다.
        warm, still = simulation.heat.samples[1].weights[1].first, findfirst(!=(simulation.heat.samples[1].weights[1].first), 1:length(simulation.heat.temperature))
        layered = NuriFlow3D.WallTemperatureSample([warm => 1.0], 1.0, nothing)
        upright = NuriFlow3D.HeatWallPatch(1, 1, patches[1].cell, patches[1].center, (1.0, 0.0, 0.0), 1.0, 1.0, Pair{Int, Float64}[], 1.0)
        far_film = NuriFlow3D.natural_film(simulation, simulation.heat, upright, layered, FixedWallTemperature(300.0), 1.0)
        simulation.heat.temperature[warm] = 60.0
        @test NuriFlow3D.natural_film(simulation, simulation.heat, upright, layered, FixedWallTemperature(300.0), 1.0, Inf, [still => 1.0]) ≈ 0.8 * far_film
        # 열린 흐름에서는 1/막³ = (1/벽 법칙의 막³ − 1/거리³) + 1/자연 대류의 막³이다. 닫힌 틈에서는 얇은 쪽을 쓴다.
        natural = 0.8 * far_film
        both(forced, distance, open) = NuriFlow3D.natural_film(simulation, simulation.heat, upright, NuriFlow3D.WallTemperatureSample([warm => 1.0], distance, nothing),
                                                               FixedWallTemperature(300.0), forced, Inf, [still => 1.0], open)
        @test both(natural, 100 * natural, true) ≈ natural / cbrt(2 - 1e-6)
        @test both(natural, 100 * natural, false) ≈ natural
        # 벽 법칙의 막이 거리와 같으면 전도뿐이다. 흐름이 보태는 열이 없으므로 더하지 않는다 (층을 칸으로 푼 상자).
        @test both(natural, natural, true) ≈ natural
        @test both(0.5 * natural, 0.5 * natural, true) ≈ 0.5 * natural
        # 층 밖이 벽보다 뜨거우면 이 식을 쓰지 않는다.
        simulation.heat.temperature[still] = 400.0
        @test NuriFlow3D.natural_film(simulation, simulation.heat, upright, layered, FixedWallTemperature(300.0), 1.0, Inf, [still => 1.0]) == 1.0
        simulation.heat.temperature[[warm, still]] .= 0.0
        # 옆으로 누운 중력에서 길이 10 m인 바닥의 층은 1 m로 보므로 벽 옆의 점 (1.5 m) 그대로 읽는다. 100 m이면 10 m로 보고, 방의 가운데 (맞은편 벽이 가까워지기 전)에서 멈춘다.
        depth(height) = begin
            mesh = simulation.heat.mesh
            weights = NuriFlow3D.outer_samples(simulation, NuriFlow3D.heat_cells(simulation)[1], mesh.patches, simulation.heat.samples, fill(height, length(mesh.patches)))
            abs(sum(weight * mesh.centers[number][2] for (number, weight) in weights[1]) - mesh.patches[1].center[2])
        end
        @test depth(10.0) ≈ 1.5
        @test 1.5 < depth(100.0) <= 5.0
        # 폭 10 m의 방: 1 m의 층 밖은 열린 흐름이고, 층이 8 m이면 맞은편 벽이 더 가깝다. 수평한 벽은 높이가 없다.
        opened(height) = NuriFlow3D.is_in_open_stream(simulation, simulation.heat.mesh.patches[1], height)
        @test opened(10.0)
        @test !opened(80.0)
        @test !opened(Inf)
        # 이상 기체 (β = 1/T)의 Ra는 가운데 온도의 세제곱에 반비례한다. 300 K의 공기와 500 K의 벽 사이는 400 K다.
        # β가 1/T가 아니면 성질이 온도와 무관하다 (이 시험의 유체와 물).
        @test NuriFlow3D.film_thinning(1 / 300, 300.0, 100.0) ≈ (300 / 400)^3
        @test NuriFlow3D.film_thinning(3e-3, 300.0, 100.0) == 1.0
        @test NuriFlow3D.film_thinning(2e-4, 300.0, 50.0) == 1.0
        @test NuriFlow3D.upright_conductance(0.7, 1e9, Inf) ≈ NuriFlow3D.upright_nusselt(0.7) * 1e3
    end

    @testset "케이스 파일" begin
        attempt(params) = NuriFlow3D.plan_internal_flow(params; base_directory=root)
        fluid = delete!(copy(cavity(1e4)["fluid"]), "expansion")
        @test_throws "needs [fluid] expansion" attempt(cavity(1e4; fluid=fluid))
        @test_throws "octree" attempt(cavity(1e4; grid=table("type" => "octree", "cell_size" => 5e-3)))
        outside = cavity(1e4)["heat"]
        outside[1]["within"] = [[0.0, 0.0]]
        @test_throws "two corners" attempt(cavity(1e4; heat=outside))
        outside[1]["within"] = [[1.0, 1.0, 1.0], [2.0, 2.0, 2.0]]
        @test_throws "no surface inside the given box" run_flow3d(cavity(1e4; heat=outside); base_directory=root)
        plan = attempt(cavity(1e4))
        @test plan.heat.buoyancy.initial ≈ 300.0
        @test plan.heat.buoyancy.gravity == (0.0, -10.0, 0.0)
    end

    # 길이 350 mm의 50 mm 네모 관. x 방향으로 1 m/s로 들어온다.
    duct(; changes...) = merge(table("fluid" => table("viscosity" => 1e-5, "density" => 1.0),
        "geometry" => table("step" => "examples/openfoam_tutorials/shapes/straight_duct.step"),
        "port" => Any[table("name" => "in", "faces" => ["flow.side.inlet"], "type" => "inflow", "velocity" => 1.0, "profile" => "uniform"),
                      table("name" => "out", "faces" => ["flow.side.outlet"], "type" => "outflow")],
        "grid" => table("cell_size" => 0.01), "turbulence" => table("model" => "none")), table((String(key) => value for (key, value) in changes)...))
    with_inflow(params, pairs...) = (merge!(params["port"][1], table(pairs...)); params)

    @testset "돌면서 들어오는 유체" begin
        # 벽이 흐름을 늦추지 않게 한다 (위쪽 벽은 유체와 같은 속도로 움직인다).
        smooth = duct(time=table("end_time" => 0.05), symmetry=table("faces" => ["flow.side.bottom", "flow.start", "flow.end"]),
                      wall=Any[table("faces" => ["flow.side.top"], "velocity" => [1.0, 0.0, 0.0])])
        result = run_flow3d(with_inflow(smooth, "swirl" => 2.0); base_directory=root)
        speed(y, z) = velocity_at(result.simulation, (-0.15, 0.025 + y, 0.025 + z))
        # 들어오는 쪽 (+x)이 회전축이다: 속도 = 2 rad/s x̂ × 자리
        @test speed(0.01, 0.0)[3] ≈ 0.02 rtol = 0.1
        @test speed(-0.01, 0.0)[3] ≈ -0.02 rtol = 0.1
        @test speed(0.0, 0.01)[2] ≈ -0.02 rtol = 0.1
        @test_throws "swirl" run_flow3d(duct(port=Any[duct()["port"][1], merge(duct()["port"][2], table("swirl" => 2.0))]); base_directory=root)
    end

    @testset "들어오는 난류의 에너지와 넓은 방으로 나가는 포트" begin
        attempt(params) = NuriFlow3D.plan_internal_flow(params; base_directory=root)
        plan = attempt(duct(turbulence=table("model" => "realizable_k_epsilon", "energy" => 0.015, "mixing_length" => 0.005)))
        # k = 3/2 (세기 × 속도)²
        @test plan.turbulence.intensity ≈ 0.1
        @test !plan.ports[2].is_total_pressure
        warm = duct(fluid=table("viscosity" => 1e-5, "density" => 1.0, "conductivity" => 0.01, "specific_heat" => 1000.0, "expansion" => 3e-3),
                    temperature=table("gravity" => [0.0, -9.81, 0.0], "initial" => 300.0),
                    heat=Any[table("name" => "floor", "faces" => ["flow.side.bottom"], "kind" => "heat_flux", "flux" => 10.0)])
        with_inflow(warm, "temperature" => 300.0)
        @test attempt(warm).ports[2].is_total_pressure
        warm["port"][2]["pressure"] = 0.0
        @test !attempt(warm).ports[2].is_total_pressure
    end
end
