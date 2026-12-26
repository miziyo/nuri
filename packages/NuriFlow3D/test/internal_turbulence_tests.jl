# 내부 유동의 난류 (Realizable k-ε + 벽 법칙) 시험이다. 긴 비교는 benchmarks/long_flow3d_turbulence.jl에 있다.
const TURBULENT_PIPE_STEP = joinpath(@__DIR__, "..", "..", "..", "examples", "step", "straight_pipe.step")

@testset "난류 내부 유동" begin
    pipe = boundary_faces(read_step(TURBULENT_PIPE_STEP; tolerance_m=5e-6))
    diameter = 0.01
    speed = 1.0
    reynolds = 1e5
    nu = speed * diameter / reynolds

    @testset "벽 법칙과 마찰 속도" begin
        @test NuriFlow3D.wall_law(0.1) ≈ 0.1 rtol = 0.03
        @test NuriFlow3D.wall_law(500.0) ≈ log(500.0) / 0.41 + 5.2 rtol = 1e-3
        for y_plus in (2.0, 12.0, 300.0)
            step = 1e-4
            slope = (NuriFlow3D.wall_law(y_plus + step) - NuriFlow3D.wall_law(y_plus - step)) / (2 * step)
            @test NuriFlow3D.wall_law_slope(y_plus) ≈ slope rtol = 1e-5
        end
        for friction in (1e-3, 0.05, 2.0)
            law_speed = friction * NuriFlow3D.wall_law(1e-3 * friction / nu)
            @test NuriFlow3D.friction_velocity(law_speed, 1e-3, nu) ≈ friction rtol = 1e-7
        end
        @test NuriFlow3D.friction_velocity(0.0, 1e-3, nu) == 0
        # 난류 에너지가 고른 흐름의 값 (u_τ²/0.3)이면 응력은 u_τ²이다. 난류가 더 세면 같은 속도에서 응력이 크다. 난류가 없으면 층류의 응력이다.
        friction = 0.05
        speed_there = friction * NuriFlow3D.wall_law(1e-3 * friction / nu)
        @test all(NuriFlow3D.wall_scales(speed_there, 1e-3, friction^2 / 0.3, nu) .≈ (friction, friction^2))
        @test NuriFlow3D.wall_scales(speed_there, 1e-3, 4 * friction^2 / 0.3, nu)[2] > 1.5 * friction^2
        @test NuriFlow3D.wall_scales(speed_there, 1e-3, 0.0, nu) == (0.0, nu * speed_there / 1e-3)
        # Moody 선도의 매끈한 관
        @test NuriFlow3D.smooth_pipe_friction(1e5) ≈ 0.0180 rtol = 0.01
        @test NuriFlow3D.smooth_pipe_friction(1e6) ≈ 0.0116 rtol = 0.01
    end

    @testset "변형률과 C_μ" begin
        grid = NuriFlow3D.StaggeredGrid((0.0, 0.0, 0.0), 0.5, (4, 4, 4))
        gradient = [0.3 -0.7 0.2; 0.5 0.1 0.9; -0.4 0.6 -0.4]
        u = NuriFlow3D.vector_field(grid)
        for d in 1:3, cell in CartesianIndices(NuriFlow3D.array_size(grid))
            u[cell, d] = sum(gradient[d, e] * NuriFlow3D.face_center(grid, cell, d)[e] for e in 1:3)
        end
        strain = (gradient + gradient') / 2
        rotation = (gradient - gradient') / 2
        magnitude, rate, shape = NuriFlow3D.strain_measures(u, CartesianIndex(3, 3, 3), grid.h)
        @test magnitude ≈ sqrt(2 * sum(abs2, strain)) rtol = 1e-10
        @test rate ≈ sqrt(sum(abs2, strain) + sum(abs2, rotation)) rtol = 1e-10
        @test shape ≈ sum(strain[i, j] * strain[j, k] * strain[k, i] for i in 1:3, j in 1:3, k in 1:3) / sum(abs2, strain)^1.5 rtol = 1e-10
        # 로그 층 (S k/ε = 1/√0.09)에서 C_μ는 0.09에 가깝다.
        @test NuriFlow3D.realizable_cmu((1.0, 1.0, 0.0), 1 / sqrt(0.09)) ≈ 0.09 rtol = 0.02
    end

    region = FluidRegion(pipe, [FlowPort("in", pipe, [3]; velocity=speed, profile=:developed), FlowPort("out", pipe, [2]; pressure=0.0)])
    simulation = InternalFlowSimulation(region, diameter / 10; nu=nu, reference_velocity=speed, reference_length=diameter, turbulence=true)
    grid, cuts, h = simulation.grid, simulation.cuts, simulation.grid.h

    @testset "아래 경계와 내부의 옆면 점성" begin
        probe = deepcopy(simulation)
        model = probe.turbulence
        fill!(probe.cuts.distance, h / 2)
        fill!(model.side_area, 0.5)
        viscosity(speed) = 0.5 * NuriFlow3D.layer_viscosity(speed, h / 2, h / 2, 0.0, nu, h)
        for d in 1:3
            along = NuriFlow3D.unit_offset(d)
            across = NuriFlow3D.unit_offset(mod1(d + 1, 3))
            cell = CartesianIndex(2, 2, 2)
            inner = cell + 2 * along
            model.near_cells = [cell, inner]
            fill!(model.friction_velocity, 0.0)
            model.friction_velocity[cell] = 0.02
            model.friction_velocity[cell + along] = 0.04
            model.friction_velocity[inner] = 0.1
            model.friction_velocity[inner - across] = 0.06
            model.friction_velocity[inner - across - along] = 0.08
            NuriFlow3D.update_face_viscosity!(probe, model)
            # 아래 경계는 한 면, 내부는 두 면의 평균이다. 가로 방향은 네 칸을 쓴다.
            @test model.side_viscosity[cell, d, d] ≈ viscosity(0.02)
            @test model.side_viscosity[inner, d, d] ≈ viscosity(0.05)
            @test model.side_viscosity[inner, d, mod1(d + 1, 3)] ≈ viscosity(0.07)
        end
    end

    @testset "옆면 대류의 공통 상한과 축별 상한" begin
        # 음의 유량에서 위쪽 먼 점이 유령층까지 벗어나면 가까운 두 점으로 닫는다.
        model = deepcopy(simulation.turbulence)
        model.is_fluid .= true
        model.side_flux .= 0.0
        upper = NuriFlow3D.array_size(grid)
        scheme = NuriFlow3D.QuickScheme()
        scale = (1.0, 1.0, 1.0)
        u = zero(simulation.u)
        for axis in 1:3
            component = mod1(axis + 1, 3)
            offset = NuriFlow3D.unit_offset(axis)
            for limit in (upper[axis], 5)
                cell = CartesianIndex(ntuple(i -> i == axis ? limit - 1 : 3, 3))
                u[cell, component] = 2.0
                u[cell + offset, component] = 6.0
                model.side_flux[cell + offset, component, axis] = -0.25
                if limit < upper[axis]
                    u[cell + 2 * offset, component] = 14.0
                end
                scalar = limit == upper[axis] ? 1000 : limit
                change = NuriFlow3D.side_convection(model, scheme, u, cell, component, axis, h, scalar, 0x3f, scale)
                @test change ≈ 1.0 / h
                across = NuriFlow3D.side_convection(model, scheme, u, cell, component, axis, h, upper, 0x3f, scale)
                # 먼 점이 실제 배열 안에 있으면 QUICK의 면값은 (6×6 + 3×2 − 14) / 8이다.
                @test across ≈ (limit == upper[axis] ? 1.0 : 0.875) / h
            end
        end
    end

    @testset "벽에 잘린 칸의 힘의 균형" begin
        # 단면 하나에서 유체 부피의 합과 벽 넓이의 합이 원의 넓이와 둘레다.
        volume, wall_area = 0.0, 0.0
        for (position, cell) in enumerate(cuts.faces[1])
            if cell[1] == 30
                share = 1 / cuts.diffusion_scale[1][position][1]
                distance = cuts.distance[cell, 1]
                gap = max((distance > 0 ? distance : cuts.aperture[cell, 1] * h / 4) / h, NuriFlow3D.SMALLEST_WALL_GAP)
                volume += share * h^2
                wall_area += cuts.friction[1][position] * share * gap * h
            end
        end
        @test volume ≈ pi * diameter^2 / 4 rtol = 0.01
        @test wall_area ≈ pi * diameter rtol = 0.01
    end

    @testset "대류가 운동량을 만들지 않음" begin
        # 벽에 닿은 칸까지 모두 더하면, 옆면으로 주고받은 운동량은 지워지고 두 끝 단면의 차이만 남는다.
        model = simulation.turbulence
        u = simulation.u
        for cell in CartesianIndices(size(model.k))
            u[cell, 1] = sin(3.0 * cell[1]) + 0.2 * cell[2] + cos(1.0 * cell[3])
        end
        model.side_flux .= 0.0
        model.side_flux[:, :, :, 1, 2] .= 0.3   # y 방향으로 고른 유량
        total, size_sum = 0.0, 0.0
        for (position, cell) in enumerate(cuts.faces[1])
            scale = cuts.diffusion_scale[1][position]
            neighbors = cuts.open_neighbors[1][position]
            change = NuriFlow3D.side_convection(model, simulation.scheme, u, cell, 1, 2, h, 1000, neighbors, scale) / scale[1]
            # 유량이 그 칸에 남지 않는 (막힌 이웃 쪽) 부분은 자기 속도로 나른다.
            lower_open, upper_open = neighbors & 0x04 != 0, neighbors & 0x08 != 0
            total += change - 0.3 * u[cell, 1] / h * (Int(upper_open) - Int(lower_open))
            size_sum += abs(change)
        end
        @test abs(total) < 1e-10 * size_sum
        u[:, :, :, 1] .= 1.0
        cell = cuts.faces[1][1]
        @test NuriFlow3D.side_convection(model, simulation.scheme, u, cell, 1, 2, h, 1000, 0x3f, (1.0, 1.0, 1.0)) == 0
    end

    @testset "들어오는 난류가 약할 때의 처음 값" begin
        # 들어오는 난류의 점성이 유체의 점성보다 작으면 그 값에서, 아니면 관 유동의 평균에서 시작한다.
        uniform = FluidRegion(pipe, [FlowPort("in", pipe, [3]; velocity=speed), FlowPort("out", pipe, [2]; pressure=0.0)])
        first_energy(; changes...) = maximum(InternalFlowSimulation(uniform, diameter / 8; nu=nu, reference_velocity=speed, reference_length=diameter,
                                                                    turbulence=true, changes...).turbulence.k)
        @test first_energy(; turbulence_intensity=1e-4, turbulence_length=0.1 * nu / speed) ≈ 1.5 * (1e-4 * speed)^2
        @test first_energy(; turbulence_intensity=0.05, turbulence_length=0.1 * diameter) > 1e-3 * speed^2
        @test first_energy() > 1e-3 * speed^2
    end

    simulation = InternalFlowSimulation(region, diameter / 10; nu=nu, reference_velocity=speed, reference_length=diameter, turbulence=true)

    @testset "묶은 QUICK" begin
        bounded, quick = BoundedQuickScheme(), QuickScheme()
        values = zeros(9, 1, 1, 1)
        face(scheme, advecting) = NuriFlow3D.face_value(scheme, values, CartesianIndex(5, 1, 1), 1, 1, advecting, 9)
        # 고르게 변하는 곳에서는 QUICK과 같다.
        values[:] .= 1.0:9.0
        @test face(bounded, 1.0) ≈ face(quick, 1.0) ≈ 4.5
        @test face(bounded, -1.0) ≈ face(quick, -1.0) ≈ 4.5
        # 값이 갑자기 바뀌면 QUICK의 면값은 두 칸 값의 밖으로 나가고, 묶은 QUICK은 나가지 않는다.
        values[:] .= [0, 0, 0, 1, 1, 1, 1, 1, 1]
        @test face(quick, 1.0) > 1
        @test face(bounded, 1.0) == 1
        # 얇은 층을 비스듬히 나르는 흐름에서 처음 값의 범위를 벗어나지 않는다.
        for (scheme, is_bounded) in ((bounded, true), (quick, false))
            line = zeros(60, 1, 1, 1)
            line[1:20] .= 1.0
            for _ in 1:100
                fluxes = [NuriFlow3D.face_value(scheme, line, CartesianIndex(i, 1, 1), 1, 1, 1.0, 60) for i in 2:60]
                line[2:59] .-= 0.1 .* diff(fluxes)
            end
            @test (maximum(line) < 1 + 1e-12 && minimum(line) > -1e-12) == is_bounded
        end
    end

    @testset "곧은 관의 마찰 (Prandtl)" begin
        status = run_until_steady!(simulation; end_time=0.2)
        @test status.steady
        friction = NuriFlow3D.smooth_pipe_friction(reynolds)
        wall_drag = pi * diameter * 0.04 * friction * speed^2 / 8
        @test wall_force(simulation, WallForceSampler(simulation)).friction[1] ≈ wall_drag rtol = 0.05
        faces = simulation.openings[1].faces
        section(x) = NuriFlow3D.section_pressure(simulation, 1, x, faces)
        @test section(0.01) - section(0.035) ≈ friction * 2.5 * speed^2 / 2 rtol = 0.06
        @test port_flow_rate(simulation, 1) + port_flow_rate(simulation, 2) ≈ 0 atol = 1e-5 * port_flow_rate(simulation, 1)
        model = simulation.turbulence
        @test all(cell -> model.k[cell] > 0 && model.epsilon[cell] > 0, model.free_cells)
    end

    @testset "온도의 벽 법칙 (Kader)" begin
        for prandtl in (0.7, 7.0)
            law(y_plus) = NuriFlow3D.thermal_wall_law(y_plus, prandtl)
            @test law(0.5) ≈ 0.5 * prandtl rtol = 0.01
            @test law(2000.0) - law(200.0) ≈ 2.12 * log(10) rtol = 0.01
            @test issorted(law.(range(0.0, 1000.0; length=500)))
        end
        # Pr = 1이면 로그 층의 온도 차이는 u⁺와 비슷하다.
        @test NuriFlow3D.thermal_wall_law(200.0, 1.0) ≈ NuriFlow3D.wall_law(200.0) rtol = 0.1
    end

    @testset "난류의 열전달 (Gnielinski)" begin
        prandtl, specific_heat = 7.0, 4200.0
        conductivity = nu * simulation.density * specific_heat / prandtl
        solve(condition) = solve_internal_heat(simulation, [HeatBoundary("wall", [1], condition)]; conductivity=conductivity,
                                               specific_heat=specific_heat, port_temperatures=[300.0, nothing])
        hot = solve(FixedWallTemperature(310.0))
        @test abs(hot.balance_W) < 1e-3 * hot.wall_heat_W[1]      # 유량의 균형 오차 (10⁻⁷쯤) × 300 K
        # 관 끝의 1 D에서 누셀 수
        area = pi * diameter^2 / 4
        last_part = [sample for sample in hot.wall if sample.center[1] > 0.03]
        heat = sum(sample.flux_W_m2 * sample.area_m2 for sample in last_part)
        bulk = 300 + (hot.wall_heat_W[1] - heat / 2) / (simulation.density * specific_heat * speed * area)
        nusselt = heat / (pi * diameter * 0.01) * diameter / conductivity / (310 - bulk)
        share = NuriFlow3D.smooth_pipe_friction(reynolds) / 8
        @test nusselt ≈ share * (reynolds - 1000) * prandtl / (1 + 12.7 * sqrt(share) * (cbrt(prandtl)^2 - 1)) rtol = 0.05

        # 같은 열을 열유속으로 주면 벽 온도가 비슷하고, 바깥 대류가 아주 세면 벽 온도를 준 것과 같다.
        flux = solve(WallHeatFlux(hot.wall_heat_W[1] / (pi * diameter * 0.04)))
        @test flux.wall_heat_W[1] ≈ hot.wall_heat_W[1] rtol = 0.01
        @test flux.wall_temperatures_K[1][1] ≈ 310 atol = 0.3
        @test solve(WallConvection(1e9, 310.0)).wall_heat_W[1] ≈ hot.wall_heat_W[1] rtol = 1e-3
        # 나가는 포트의 가장자리로 조금 되돌아오는 유체는 온도를 거의 바꾸지 않는다. 많이 되돌아오면 온도를 달라고 한다.
        edge = argmin(face -> cuts.aperture[face, 1], simulation.openings[2].faces)
        leaving = simulation.u[edge, 1]
        simulation.u[edge, 1] = -0.1 * speed
        @test solve(FixedWallTemperature(310.0)).port_temperatures_K[2] ≈ hot.port_temperatures_K[2] atol = 0.02
        simulation.u[edge, 1] = -1e3 * speed
        @test_throws ArgumentError solve(FixedWallTemperature(310.0))
        simulation.u[edge, 1] = leaving
        # 섞임이 없으면 (층류) 훨씬 적은 열이 간다.
        still = simulation.turbulence
        simulation.turbulence = nothing
        @test solve(FixedWallTemperature(310.0)).wall_heat_W[1] < 0.5 * hot.wall_heat_W[1]
        simulation.turbulence = still
    end

    @testset "모서리 옆의 열저항" begin
        # 옆벽이 더 가까워도 벽 조각의 열저항은 그 조각에서 읽는 점까지의 거리 (1.5칸)로 정한다.
        solved, numbers = NuriFlow3D.solved_faces(simulation), NuriFlow3D.heat_cells(simulation)[1]
        for depth in (0.4, 1.0, 3.0)
            # 옆벽 (z 방향)에서 `depth`칸, 가상의 벽 조각에서 1.5칸 떨어진 점을 읽는다.
            center = (0.02, -1.5 * h, -diameter / 2 + depth * h)
            sample = NuriFlow3D.wall_temperature_sample(simulation, solved, numbers, center, (0.0, -1.0, 0.0))
            film = NuriFlow3D.thermal_film(simulation, sample, nu / 7)
            cells = [(findfirst(==(number), numbers), weight) for (number, weight) in sample.weights]
            distance = sum(weight * (NuriFlow3D.cell_center(grid, cell)[2] - center[2]) for (cell, weight) in cells)
            @test distance ≈ 1.5 * h rtol = 1e-6
            # 속도의 크기는 흐름의 벽 법칙이 같은 자리에서 쓰는 값과 같다.
            velocity, _ = NuriFlow3D.wall_scales(speed, 1.5 * h, NuriFlow3D.wall_energy(simulation, center), nu)
            @test film ≈ nu / 7 * NuriFlow3D.thermal_wall_law(1.5 * h * velocity / nu, 7.0) / velocity rtol = 1e-6
        end
    end

    @testset "비스듬한 벽의 열린 넓이" begin
        # 관축 방향의 고른 흐름은 벽에 잘린 칸에서도 새지 않는다.
        slanted = boundary_faces(read_step(joinpath(dirname(TURBULENT_PIPE_STEP), "slanted_pipe.step"); tolerance_m=5e-6))
        axis = (0.8, 0.48, 0.36)
        region = FluidRegion(slanted, [FlowPort("in", slanted, [3]; velocity=speed), FlowPort("out", slanted, [2]; pressure=0.0)])
        grid = NuriFlow3D.internal_flow_grid(region, diameter / 8)
        cuts = NuriFlow3D.cut_walls(grid, region; turbulent=true)
        leaks = Float64[]
        for cell in NuriFlow3D.interior_cells(grid)
            faces = [(CartesianIndex(cell + side * NuriFlow3D.unit_offset(d)), d, side) for d in 1:3 for side in 0:1]
            # 막아 둔 아주 좁은 면 (0.5 % 아래)이 없는 잘린 칸만 본다. 포트 근처는 뺀다.
            if 0.02 < sum(NuriFlow3D.cell_center(grid, cell) .* axis) < 0.08 && all(face -> cuts.aperture[face[1], face[2]] > 0, faces)
                push!(leaks, sum(axis[d] * (2 * side - 1) * cuts.aperture[face, d] for (face, d, side) in faces))
            end
        end
        @test length(leaks) > 100
        @test sqrt(sum(abs2, leaks) / length(leaks)) < 2e-3
    end

    @testset "넓은 통으로 나오는 관" begin
        tank_diameter = 0.004
        tank = boundary_faces(read_step(joinpath(dirname(TURBULENT_PIPE_STEP), "pipe_tank.step"); tolerance_m=2e-6))
        region = FluidRegion(tank, [FlowPort("in", tank, [7]; velocity=speed, profile=:developed), FlowPort("out", tank, [6]; pressure=0.0)])
        simulation = InternalFlowSimulation(region, tank_diameter / 6; nu=speed * tank_diameter / 1e5, reference_velocity=speed,
                                            reference_length=tank_diameter, turbulence=true)
        model = simulation.turbulence
        for _ in 1:5
            step!(simulation; dt=stable_time_step(simulation))
        end
        NuriFlow3D.measure_flux!(model, simulation)
        aperture = simulation.cuts.aperture
        # 운동량 칸마다 드나드는 유량의 합은 0이고, 막힌 면에는 유량이 가지 않는다.
        change(cell, d) = sum(model.side_flux[cell + NuriFlow3D.unit_offset(e), d, e] - model.side_flux[cell, d, e] for e in 1:3)
        middle = [cell for cell in simulation.cuts.faces[1] if 0.006 < NuriFlow3D.face_center(simulation.grid, cell, 1)[1] < 0.034]
        @test maximum(cell -> abs(change(cell, 1)), middle) < 1e-3 * speed
        jumps = [index for index in findall(model.is_area_jump) if index[4] == 1]
        @test !isempty(jumps)
        @test all(index -> min(aperture[index], aperture[index - CartesianIndex(1, 0, 0, 0)]) < 1, jumps)
        log = NuriFlow3D.NuriCore.DecisionLog()
        NuriFlow3D.warn_sudden_expansion!(log, simulation)
        @test occursin("주의", log.decisions[end].reason)
    end

    @testset "유입 유량 바꾸기" begin
        # 유량을 바꾼 풀이의 유입 속도와 k, ε은 그 유량으로 새로 만든 풀이와 같다.
        flow(first_speed, profile) = begin
            ports = [adjustable_port("in", pipe, [3]; velocity=first_speed, profile=profile), FlowPort("out", pipe, [2]; pressure=0.0)]
            InternalFlowSimulation(FluidRegion(pipe, ports, SlidingWall[]), diameter / 8; nu=nu,
                                   reference_velocity=speed, reference_length=diameter, turbulence=true)
        end
        for profile in (:developed, :uniform)
            changed, fresh = flow(speed, profile), flow(4 * speed, profile)
            port = changed.region.ports[1]
            before = copy(changed.turbulence.inlets[1])
            set_port!(changed, 1; flow_rate=4 * speed * port.area_m2)
            @test changed.turbulence.inlets[1] == fresh.turbulence.inlets[1] != before
            NuriFlow3D.set_inflow!(changed.u, changed.openings[1], 0.0)
            faces = changed.openings[1].faces
            @test [changed.u[face, port.axis] for face in faces] ≈ [fresh.u[face, port.axis] for face in faces]
        end
    end

    @testset "시간에 따라 변하는 난류" begin
        table(pairs...) = Dict{String, Any}(pairs...)
        shape = joinpath(@__DIR__, "..", "..", "..", "examples", "openfoam_tutorials", "shapes", "cavity.step")
        # 멈춘 유체가 뚜껑에 끌려 흐르기 시작한다. 0.05초 뒤의 속도를 시간 단계를 바꿔 푼다.
        started(cfl; steps...) = run_flow3d(table("fluid" => table("viscosity" => 1e-5), "geometry" => table("step" => shape),
            "wall" => [table("faces" => ["flow.side.top"], "velocity" => [1.0, 0.0, 0.0])],
            "symmetry" => table("faces" => ["flow.start", "flow.end"]), "grid" => table("cell_size" => 0.0025),
            "turbulence" => table("model" => "realizable_k_epsilon"),
            "time" => table("mode" => "transient", "initial" => "rest", "end_time" => 0.05, "cfl" => cfl)))
        long, short = started(0.5), started(0.05)
        @test long.simulation.turbulence.sweeps !== nothing
        speed = maximum(abs, short.simulation.u)
        @test maximum(abs, long.simulation.u - short.simulation.u) < 0.02 * speed
        @test maximum(abs, long.simulation.turbulence.k - short.simulation.turbulence.k) < 0.05 * maximum(short.simulation.turbulence.k)
        # 남긴 흐름을 읽은 뒤에는 난류 에너지도 마지막 값으로 돌아온다.
        last_energy = copy(long.simulation.turbulence.k)
        means = NuriFlow3D.each_frame(shown -> sum(shown.turbulence.k), long.simulation, long.history)
        @test !allequal(means)
        @test long.simulation.turbulence.k == last_energy
        # 되풀이로 푼 값은 음해법의 식을 만족한다: 확산만 있는 k의 식
        simulation, model = long.simulation, long.simulation.turbulence
        cells = model.free_cells
        before, after = copy(model.k), copy(model.k)
        sinks = zeros(size(before))
        damping(cell) = NuriFlow3D.transport_damping(model, cell, simulation.grid.h, simulation.nu, 1.0)
        dt = 1 / maximum(damping, cells)
        diffusion(field, cell) = NuriFlow3D.scalar_diffusion(field, model, cell, simulation.grid.h, simulation.nu, 1.0)
        for cell in cells
            after[cell] = before[cell] + dt * diffusion(before, cell) / (1 + dt * damping(cell))
        end
        NuriFlow3D.sweep_scalar!(before, after, simulation, model, dt, 1.0, sinks, cells)
        @test maximum(cell -> abs(after[cell] - before[cell] - dt * diffusion(after, cell)), cells) < 0.01 * maximum(before)
    end

    @testset "케이스 파일" begin
        table(pairs...) = Dict{String, Any}(pairs...)
        case(reynolds_number) = table(
            "fluid" => table("viscosity" => speed * diameter / reynolds_number),
            "geometry" => table("step" => TURBULENT_PIPE_STEP),
            "port" => [table("faces" => [3], "type" => "inflow", "velocity" => speed), table("faces" => [2], "type" => "outflow")],
            "grid" => table("cell_size" => diameter / 8), "time" => table("end_time" => 0.004))
        settings(result) = Dict(decision.name => decision.value for decision in result.decisions)
        chosen = settings(run_flow3d(case(1e5)))
        @test chosen["turbulence.model"] == "realizable_k_epsilon"
        @test chosen["port.port1.profile"] == "developed"
        @test chosen["turbulence.wall_y_plus"] > 30
        @test !("turbulence.sudden_expansion" in keys(chosen))
        @test settings(run_flow3d(case(100)))["turbulence.model"] == "none"
        uniform = case(1e5)
        uniform["port"][1]["profile"] = "uniform"
        uniform["turbulence"] = table("model" => "none")
        uniform["time"]["scheme"] = "bounded_quick"
        chosen = settings(run_flow3d(uniform))
        @test chosen["turbulence.model"] == "none"
        @test chosen["port.port1.profile"] == "uniform"
        @test chosen["time.scheme"] == "bounded_quick"
        uniform["grid"]["type"] = "octree"
        @test_throws "bounded_quick" run_flow3d(uniform)
        delete!(uniform["grid"], "type")
        delete!(uniform["time"], "scheme")
        @test "flow.reynolds_number" in keys(chosen)
        # 난류 세기는 고른 속도의 유입에 쓴다.
        uniform["turbulence"] = table("intensity" => 0.1)
        strong = run_flow3d(uniform).simulation.turbulence
        @test strong.inlets[1][1][3] ≈ 1.5 * 0.1^2
        for change! in (params -> params["turbulence"] = table("model" => "k_omega"),
                        params -> params["turbulence"] = table("intensity" => 2.0),
                        params -> params["turbulence"] = table("name" => "x"),
                        params -> begin
                            params["turbulence"] = table("model" => "realizable_k_epsilon")
                            params["grid"]["type"] = "octree"
                        end)
            params = case(1e5)
            change!(params)
            @test_throws ArgumentError run_flow3d(params)
        end
        # 섞임 길이는 고른 속도로 들어오는 ε을 정한다: ε = C_μ^(3/4) k^(3/2) / l
        uniform["turbulence"] = table("intensity" => 0.1, "mixing_length" => 1e-3)
        short = run_flow3d(uniform).simulation.turbulence
        @test short.inlets[1][1][4] ≈ 0.09^0.75 * (1.5 * 0.1^2)^1.5 / 1e-3
        # 대칭면 두 개 사이의 칸 하나로 2D 난류를 푼다.
        shape = joinpath(@__DIR__, "..", "..", "..", "examples", "openfoam_tutorials", "shapes", "cavity.step")
        cavity = table("fluid" => table("viscosity" => 1e-5), "geometry" => table("step" => shape),
                       "wall" => [table("faces" => ["flow.side.top"], "velocity" => [1.0, 0.0, 0.0])],
                       "symmetry" => table("faces" => ["flow.start", "flow.end"]), "grid" => table("cell_size" => 0.0025),
                       "time" => table("end_time" => 0.05))
        flat = run_flow3d(cavity).simulation
        @test flat.turbulence !== nothing
        @test maximum(abs, flat.u[:, :, :, 1]) > 0.1
        @test maximum(cell -> abs(flat.u[cell, 3]), NuriFlow3D.interior_cells(flat.grid)) < 1e-9
        for change! in (params -> params["heat"] = [table("faces" => ["flow.side.top"], "kind" => "temperature", "temperature" => 300.0)],
                        params -> params["grid"] = table("type" => "octree"), params -> params["symmetry"] = table("faces" => [1], "side" => 1))
            params = deepcopy(cavity)
            change!(params)
            @test_throws ArgumentError run_flow3d(params)
        end
        # 켤 수 없는 흐름에서는 까닭을 적고 끈다.
        log = NuriFlow3D.NuriCore.DecisionLog()
        obstacle = NuriFlow3D.turbulence_obstacle(; circuit=true, octree=false)
        @test !NuriFlow3D.turbulence_from_table(table(), 1e5, obstacle, log).model
        @test occursin("1D 회로", log.decisions[end].reason)

        # 온도를 풀어도 난류 모형을 켜고, 벽 법칙을 쓰므로 온도 때문에 칸을 늘리지 않는다.
        heated = case(1e5)
        merge!(heated["fluid"], table("density" => 1000.0, "conductivity" => 0.6, "specific_heat" => 4200.0))
        heated["port"][1]["temperature"] = 300.0
        heated["heat"] = [table("name" => "wall", "faces" => [1], "kind" => "temperature", "temperature" => 310.0)]
        result = run_flow3d(heated)
        chosen = settings(result)
        @test chosen["turbulence.model"] == "realizable_k_epsilon"
        @test !("heat.wall.layer_cells" in keys(chosen))
        @test Dict(result.report)["wall_heat_W"] > 0
        delete!(heated["grid"], "cell_size")
        plan(; options...) = NuriFlow3D.plan_internal_flow(heated; options...)
        @test plan().cell_size ≈ diameter / NuriFlow3D.AUTO_CELLS_ACROSS_PORT rtol = 1e-3
        # 층류로 풀 때는 얇은 층에 맞춘 가는 칸을 쓴다.
        @test !plan(; adjustable_inflow=true, inflow_history=true).turbulence.model
        @test plan(; adjustable_inflow=true, inflow_history=true).cell_size < diameter / 40
        # 1D 회로가 정한 유량이 시간에 따라 변하지 않으면 난류 모형을 쓴다.
        @test plan(; adjustable_inflow=true).turbulence.model
    end

    @testset "거친 칸의 답에서 시작하기" begin
        settings = (nu=nu, reference_velocity=speed, reference_length=diameter)
        coarse = InternalFlowSimulation(region, diameter / 6; turbulence=true, settings...)
        run_until_steady!(coarse; end_time=0.02, cfl=1.0)
        fine = start_from!(InternalFlowSimulation(region, diameter / 10; turbulence=true, settings...), coarse)
        center = (0.02, 0.0, 0.0)
        still = InternalFlowSimulation(region, diameter / 10; turbulence=true, settings...)
        @test abs(velocity_at(fine, center)[1] / velocity_at(coarse, center)[1] - 1) < 0.02
        @test NuriFlow3D.fluid_pressure(fine, center) ≈ NuriFlow3D.fluid_pressure(coarse, center) rtol = 0.02
        # 두 포트의 유량이 맞는다 (발산이 없다).
        @test port_flow_rate(fine, 1) ≈ -port_flow_rate(fine, 2) rtol = 1e-4
        # 난류도 옮긴다.
        middle = CartesianIndex(ntuple(a -> floor(Int, (center[a] - fine.grid.origin[a]) / fine.grid.h) + 2, 3))
        @test fine.turbulence.k[middle] != still.turbulence.k[middle]
        @test fine.turbulence.k[middle] in coarse.turbulence.k
        # 같은 시간만 풀면 멈춘 유체에서 시작한 풀이보다 정상에 가깝다.
        from_coarse = run_until_steady!(fine; end_time=0.01, cfl=1.0)
        from_rest = run_until_steady!(still; end_time=0.01, cfl=1.0)
        @test from_coarse.residual < from_rest.residual
        @test_throws ArgumentError start_from!(InternalFlowSimulation(region, diameter / 10; settings...), coarse)
        # 케이스 표로 풀 때는 `initial_field`로 준다. 같은 칸으로 한 단계만 풀면 그 답이 그대로 남는다.
        case = Dict{String, Any}(
            "fluid" => Dict{String, Any}("viscosity" => 1e-7), "geometry" => Dict{String, Any}("step" => TURBULENT_PIPE_STEP),
            "port" => [Dict{String, Any}("faces" => [3], "type" => "inflow", "velocity" => 1.0), Dict{String, Any}("faces" => [2], "type" => "outflow")],
            "grid" => Dict{String, Any}("cell_size" => diameter / 6), "time" => Dict{String, Any}("end_time" => 0.004))
        first_answer = run_flow3d(case).simulation
        case["time"]["end_time"] = 1e-5
        started, still = run_flow3d(case; initial_field=first_answer).simulation, run_flow3d(case).simulation
        change(answer) = maximum(abs, answer.turbulence.k - first_answer.turbulence.k) / maximum(first_answer.turbulence.k)
        @test velocity_at(started, center)[1] ≈ velocity_at(first_answer, center)[1] rtol = 0.02
        @test change(started) < 0.05 < change(still)
        case["time"]["mode"] = "transient"
        @test_throws "initial_field" run_flow3d(case; initial_field=first_answer)
    end
end
