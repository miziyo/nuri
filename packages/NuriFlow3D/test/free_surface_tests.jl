# 자유 수면 (작업 108) 단위 시험: 칸 안 평면 기하, 수송 보존, 정지 수면, 자유 낙하, 부력, 출렁임 주기, 케이스 파일.

const TEST_WATER_AIR = FluidPair(1000.0, 1.2, 1.0e-3, 1.8e-5)

slip_box() = DomainBoundaries((SlipBC(), SlipBC(), SlipBC()), (SlipBC(), SlipBC(), SlipBC()))

@testset "자유 수면" begin
    @testset "평면이 자른 부피와 역함수" begin
        # 해석값: 축에 수직인 평면, 대각 평면, 모서리 사면체 (α³/6)
        @test plane_volume((1.0, 0.0, 0.0), 0.3) ≈ 0.3
        @test plane_volume((-1.0, 0.0, 0.0), -0.3) ≈ 0.7
        @test plane_volume((1.0, 1.0, 0.0), 0.5) ≈ 0.125
        @test plane_volume((1.0, 1.0, 1.0), 0.6) ≈ 0.6^3 / 6
        @test plane_volume((1.0, 1.0, 1.0), 1.5) ≈ 0.5
        worst = 0.0
        components = (-1.0, -0.37, -1e-9, 0.0, 0.2, 0.45, 1.0)
        for a in components, b in components, c in components
            if abs(a) + abs(b) + abs(c) < 1e-6
                continue
            end
            for volume in (0.0, 1e-9, 0.01, 0.2, 0.5, 0.73, 0.999, 1.0)
                worst = max(worst, abs(plane_volume((a, b, c), plane_offset((a, b, c), volume)) - volume))
            end
        end
        @test worst < 1e-9
        # 판으로 나눈 부피의 합 = 전체
        normal = (0.3, -0.5, 0.2)
        alpha = plane_offset(normal, 0.4)
        @test slab_volume(normal, alpha, 2, 0.0, 0.25) + slab_volume(normal, alpha, 2, 0.25, 0.75) ≈ 0.4
    end

    @testset "경계면 법선: 기울어진 평면" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 8, (8, 8, 8))
        fraction = scalar_field(grid)
        exact = (0.25, 0.1, 0.65)
        for cell in CartesianIndices(array_size(grid))
            corner = cell_center(grid, cell) .- grid.h / 2
            fraction[cell] = plane_volume(exact, (0.5 - sum(exact .* corner)) / grid.h)
        end
        for cell in interior_cells(grid)
            if 0.2 < fraction[cell] < 0.8 && all(2 .< Tuple(cell) .< 9)
                @test maximum(abs.(interface_normal(fraction, cell) .- exact)) < 0.06
            end
        end
    end

    @testset "정지 수면은 움직이지 않고 압력은 ρ g d" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 16, (8, 8, 16))
        simulation = FreeSurfaceSimulation(grid, closed_box_boundaries(), liquid_below_level(3, 0.53); fluids=TEST_WATER_AIR)
        volume = liquid_volume(simulation)
        @test volume ≈ 0.25 * 0.53
        for n in 1:40
            step!(simulation)
        end
        @test maximum(abs, simulation.u) < 1e-5
        @test liquid_volume(simulation) ≈ volume rtol = 1e-7
        gas_part = 1.2 * 9.81 * (1 - 1 / 32 - 0.53)
        @test simulation.pressure[4, 4, 2] ≈ 1000 * 9.81 * (0.53 - 1 / 32) + gas_part rtol = 1e-4
        @test liquid_height(simulation, (0.2, 0.2, 0.0), 3) ≈ 0.53 rtol = 1e-6
    end

    @testset "균일 속도와 부피 보존: 밀도비 833 물방울" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 16, (16, 16, 16))
        simulation = FreeSurfaceSimulation(grid, slip_box(), Sphere((0.5, 0.5, 0.5), 0.22); fluids=TEST_WATER_AIR,
                                           gravity=(0.0, 0.0, 0.0), reference_velocity=1.0)
        velocity = (0.9, -0.5, 0.3)
        volume = liquid_volume(simulation)
        # 투영 없이 수송만 한다: 균일 속도는 밀도가 바뀌는 칸에서도 그대로여야 한다.
        for d in 1:3
            view(simulation.u, :, :, :, d) .= velocity[d]
        end
        old_u = copy(simulation.u)
        old_fraction = copy(simulation.fraction)
        new_fraction = similar(old_fraction)
        flux = scalar_field(grid)
        dt = 0.4 * grid.h / sum(abs.(velocity))
        compression = ifelse.(old_fraction .> 0.5, 1.0, 0.0)
        for axis in 1:3
            NuriFlow3D.sweep_fraction!(new_fraction, flux, old_fraction, compression, old_u, grid, axis, dt)
            new_u = copy(old_u)
            NuriFlow3D.sweep_momentum!(new_u, old_u, old_u, flux, old_fraction, new_fraction, TEST_WATER_AIR, grid, axis, dt)
            @test maximum(abs.(new_u .- old_u)) < 1e-13
            old_fraction .= new_fraction
        end
        @test sum(view(new_fraction, 2:17, 2:17, 2:17)) * grid.h^3 ≈ volume rtol = 1e-12
        @test all(-1e-12 .<= new_fraction .<= 1 + 1e-12)
    end

    @testset "자유 낙하하는 물방울" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 16, (16, 16, 32))
        simulation = FreeSurfaceSimulation(grid, slip_box(), Sphere((0.5, 0.5, 1.4), 0.2); fluids=TEST_WATER_AIR)
        volume = liquid_volume(simulation)
        momentum_height() = sum(simulation.fraction[cell] * cell_center(grid, cell)[3] for cell in interior_cells(grid)) * grid.h^3 / volume
        start = momentum_height()
        run_free_surface!(simulation; end_time=0.25)
        # 공기 저항과 부가 질량은 1% 안이다. 나머지 차이는 격자 오차다 (h = 1/16에서 3%, 가는 격자에서 준다).
        @test start - momentum_height() ≈ 0.5 * 9.81 * 0.25^2 rtol = 0.05
        @test liquid_volume(simulation) ≈ volume rtol = 1e-8
        @test all(-1e-6 .<= simulation.fraction .<= 1 + 1e-6)
    end

    @testset "잠긴 구의 부력 (BDIM 몸)" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 24, (24, 24, 24))
        simulation = FreeSurfaceSimulation(grid, slip_box(), liquid_below_level(3, 0.8); fluids=TEST_WATER_AIR,
                                           shape=Sphere((0.5, 0.5, 0.4), 0.2))
        for n in 1:5
            step!(simulation)
        end
        force = body_pressure_force(simulation)
        @test maximum(abs, simulation.u) < 1e-5
        @test abs(force[1]) < 1e-3
        @test force[3] ≈ 1000 * 9.81 * 4 / 3 * pi * 0.2^3 rtol = 0.03
    end

    @testset "몸의 벽은 미끄럼 벽" begin
        # 격자선에 맞춘 상자 (x = 0.25~0.75): 벽을 따라가는 속도는 줄지 않고 벽을 뚫는 속도만 막힌다.
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 16, (16, 16, 16))
        body = NuriFlow3D.measure_slip_body(grid, Box((0.5, 0.5, 0.5), (0.5, 0.5, 0.5)))
        fluid_cell = CartesianIndex(14, 9, 9)   # x 중심 0.75 + h/2: 벽에 붙은 유체 칸
        solid_cell = CartesianIndex(13, 9, 9)
        @test body.fluid_fraction[fluid_cell, 1] == 0     # 벽 위의 법선 면은 막혔다.
        @test body.fluid_fraction[fluid_cell, 2] ≈ 1.0
        @test body.fluid_fraction[fluid_cell, 3] ≈ 1.0
        @test all(body.fluid_fraction[solid_cell, d] < 1e-12 for d in 2:3)
        @test all(body.first_moment .== 0)
        # 일부만 가린 면의 열린 넓이: 벽이 면을 1/4 지점에서 자르면 3/4, 45° 벽이 가운데를 지나면 1/2.
        @test NuriFlow3D.open_face_share(0.25, (0.0, 0.0, 1.0), 1) ≈ 0.75
        @test NuriFlow3D.open_face_share(-0.25, (0.0, 0.0, -1.0), 1) ≈ 0.25
        @test NuriFlow3D.open_face_share(0.0, (0.0, sqrt(0.5), sqrt(0.5)), 1) ≈ 0.5
        # 비스듬히 잘린 벽 (평면 2x + z = 1 아래가 몸)의 넓이 비율은 원점 평면 식과 같다.
        slope = 1 / sqrt(5)
        @test NuriFlow3D.open_face_share(0.1, (2 * slope, 0.0, slope), 2) ≈
              1 - plane_volume((2.0, 0.0, 1.0), 1.5 - 0.1 * sqrt(5))
    end

    @testset "부분 충전 유령 칸의 유입과 역류" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1.0, (4, 4, 4))
        fraction = fill(0.25, array_size(grid))
        inlet = LiquidInflowBC(0.5, (0.0, 0.0, 0.0), (4.0, 4.0, 4.0))
        for axis in 1:3, sign in (-1, 1)
            # 한 줄을 따라 한 걸음에 칸 부피의 1/4이 들어오고 반대편으로 같은 양이 나간다.
            face(i) = CartesianIndex(Base.setindex((2, 2, 2), i, axis))
            u = vector_field(grid)
            for i in 2:6
                u[face(i), axis] = sign * 0.5
            end
            donor = face(sign > 0 ? 1 : 6)
            @test NuriFlow3D.liquid_flux(fraction, donor, axis, sign * 0.25) == sign * 0.25 * 0.25
            # 가로 면의 높이는 0.5다. 열린 경계로 들어오는 물의 비율은 바깥 수위로 정한다.
            for (condition, share) in ((inlet, 1.0), (OpenBC(0.375), 0.375))
                sides = Base.setindex((SlipBC(), SlipBC(), SlipBC()), condition, axis)
                boundaries = NuriFlow3D.FreeSurfaceBoundaries(DomainBoundaries(sides, sides), mod1(axis + 1, 3), 1.0, 0.0)
                result, flux = scalar_field(grid), scalar_field(grid)
                NuriFlow3D.sweep_fraction!(result, flux, fraction, fraction .> 0.5, u, grid, axis, 0.5, boundaries)
                @test flux[face(sign > 0 ? 2 : 6)] ≈ sign * 0.25 * share
                @test flux[face(sign > 0 ? 6 : 2)] ≈ sign * 0.25 * 0.25
                @test sum(result[cell] - fraction[cell] for cell in interior_cells(grid)) ≈ 0.25 * (share - 0.25)
            end
        end
    end

    @testset "유입과 열린 경계" begin
        # 바깥 물 높이와 같은 정지 수면은 움직이지 않는다.
        slip = SlipBC()
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.05, (16, 4, 8))
        still = FreeSurfaceSimulation(grid, DomainBoundaries((slip, slip, slip), (OpenBC(0.21), slip, OpenBC())),
                                      liquid_below_level(3, 0.21); fluids=TEST_WATER_AIR)
        for n in 1:20
            step!(still)
        end
        @test maximum(abs, still.u) < 1e-5
        # 일정한 수로 흐름: 깊이 0.2 m, 속도 0.5 m/s가 그대로 남고 유량과 부피 수지가 맞는다.
        inlet = LiquidInflowBC(0.5, (0.0, -1.0, 0.0), (0.0, 1.0, 0.2))
        channel = FreeSurfaceSimulation(grid, DomainBoundaries((inlet, slip, slip), (OpenBC(0.2), slip, OpenBC())),
                                        liquid_below_level(3, 0.2); fluids=TEST_WATER_AIR, initial_velocity=(0.5, 0.0, 0.0))
        start_volume = liquid_volume(channel)
        run_free_surface!(channel; end_time=2.0)
        @test liquid_height(channel, (0.4, 0.1, 0.0), 3) ≈ 0.2 atol = 1e-3
        @test velocity_at(channel, (0.4, 0.1, 0.1))[1] ≈ 0.5 atol = 5e-3
        @test channel.entered_volume ≈ 0.5 * 0.2 * 0.2 * 2.0 rtol = 1e-9
        @test abs(liquid_volume(channel) - start_volume - channel.entered_volume + channel.left_volume) < 1e-6 * start_volume
        # 유입 창: 유량은 창이 칸 경계와 어긋나도 speed × 넓이다.
        window = LiquidInflowBC(1.0, (0.0, 0.03, 0.12), (0.0, 0.11, 0.33))
        filling = FreeSurfaceSimulation(grid, DomainBoundaries((window, slip, slip), (slip, slip, OpenBC())),
                                        (center, size) -> 0.0; fluids=TEST_WATER_AIR)
        run_free_surface!(filling; end_time=0.5)
        @test filling.entered_volume ≈ 0.08 * 0.21 * 0.5 rtol = 1e-9
        @test liquid_volume(filling) ≈ filling.entered_volume rtol = 1e-6
        # 공기가 나갈 길이 없는 유입과 비스듬한 중력의 열린 경계는 오류다.
        sealed = DomainBoundaries((inlet, slip, slip), (slip, slip, slip))
        @test_throws ArgumentError FreeSurfaceSimulation(grid, sealed, liquid_below_level(3, 0.2); fluids=TEST_WATER_AIR)
        opened = DomainBoundaries((slip, slip, slip), (slip, slip, OpenBC()))
        @test_throws ArgumentError FreeSurfaceSimulation(grid, opened, liquid_below_level(3, 0.2); fluids=TEST_WATER_AIR,
                                                         gravity=(1.0, 0.0, -9.81))
    end

    @testset "표면 장력: 구의 곡률" begin
        errors = Float64[]
        for cells in (10, 20, 40)
            grid = StaggeredGrid((0.0, 0.0, 0.0), 0.5 / cells, (2 * cells, 2 * cells, 2 * cells))
            fraction = scalar_field(grid)
            NuriFlow3D.set_liquid_fraction!(fraction, grid, Sphere((0.513, 0.487, 0.504), 0.25); parts=4)
            curvature = measure_curvature!(scalar_field(grid), fraction, grid)
            relative = [abs(curvature[cell] / 8 - 1) for cell in interior_cells(grid) if !isnan(curvature[cell])]
            push!(errors, sum(relative) / length(relative))
        end
        @test errors[2] < 0.05
        @test errors[3] < errors[2] < errors[1]
        # 수평 수면은 벽에서도 곡률이 0이다.
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 8, (8, 8, 8))
        flat = scalar_field(grid)
        NuriFlow3D.set_liquid_fraction!(flat, grid, liquid_below_level(3, 0.45))
        level_curvature = measure_curvature!(scalar_field(grid), flat, grid)
        @test all(value -> isnan(value) || abs(value) < 1e-9, level_curvature)
    end

    @testset "표면 장력: 정지한 물방울" begin
        diameter = 4e-3
        sigma = 0.072
        grid = StaggeredGrid((0.0, 0.0, 0.0), diameter / 16, (32, 32, 32))
        drop = Sphere((diameter, 1.01 * diameter, 0.99 * diameter), diameter / 2)
        simulation = FreeSurfaceSimulation(grid, slip_box(), drop; fluids=TEST_WATER_AIR, gravity=(0.0, 0.0, 0.0), surface_tension=sigma)
        start = liquid_volume(simulation)
        speed_scale = sqrt(sigma / (1000.0 * diameter))
        fastest = 0.0
        for n in 1:100
            step!(simulation)
            fastest = max(fastest, maximum(abs, simulation.u))
        end
        inside = pressure_at(simulation, (diameter, diameter, diameter))
        outside = pressure_at(simulation, (0.1, 0.1, 0.1) .* diameter)
        @test inside - outside ≈ 4 * sigma / diameter rtol = 0.05
        @test fastest <= 0.02 * speed_scale
        @test liquid_volume(simulation) ≈ start rtol = 1e-6
        # 중력이 있는 정지 수면은 표면 장력을 켜도 움직이지 않는다.
        pool_grid = StaggeredGrid((0.0, 0.0, 0.0), 1e-3, (16, 16, 16))
        pool = FreeSurfaceSimulation(pool_grid, slip_box(), liquid_below_level(3, 8.3e-3); fluids=TEST_WATER_AIR, surface_tension=sigma)
        for n in 1:20
            step!(pool)
        end
        @test maximum(abs, pool.u) < 1e-6
        @test_throws ArgumentError FreeSurfaceSimulation(grid, slip_box(), drop; fluids=TEST_WATER_AIR, surface_tension=-1.0)
    end

    @testset "접촉각: 두 판 사이 수면의 곡률과 물이 오르는 힘" begin
        wall = VelocityBC((0.0, 0.0, 0.0))
        plates = DomainBoundaries((wall, SlipBC(), SlipBC()), (wall, SlipBC(), SlipBC()))
        for angle in (45, 120)
            # 너비 1인 판 사이의 수면은 반지름 1/(2 |cos θ|)인 원호다: κ = −2 cos θ.
            grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 20, (20, 2, 40))
            radius, side = 0.5 / abs(cosd(angle)), sign(cosd(angle))
            surface(x) = 1 + side * (radius - sqrt(radius^2 - (x - 0.5)^2))
            fraction = scalar_field(grid)
            NuriFlow3D.set_liquid_fraction!(fraction, grid, function (center, h)
                sum(clamp((surface(center[1] + h * ((n - 0.5) / 20 - 0.5)) - center[3]) / h + 0.5, 0.0, 1.0) for n in 1:20) / 20
            end)
            curvature = measure_curvature!(scalar_field(grid), fraction, grid; walls=NuriFlow3D.wall_contact_slopes(plates, angle))
            measured = [curvature[cell] for cell in interior_cells(grid) if 0 < fraction[cell] < 1]
            @test all(value -> isapprox(value, -2 * cosd(angle); rtol=0.03), measured)
        end
        # 관 안의 물은 처음에 가속도 g (H/z − 1)로 오른다. H = 2 σ cos θ/(ρ g w)는 평형 높이다.
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1e-4, (10, 2, 120))
        tube = DomainBoundaries((wall, SlipBC(), OpenBC(0.0)), (wall, SlipBC(), OpenBC()))
        simulation = FreeSurfaceSimulation(grid, tube, liquid_below_level(3, 8e-3); fluids=TEST_WATER_AIR, surface_tension=0.0707106, contact_angle_deg=45)
        run_free_surface!(simulation; end_time=0.012)
        rise = liquid_volume(simulation) / (1e-3 * 2e-4) - 8e-3
        balance = 2 * 0.0707106 * cosd(45) / (1000 * 9.81 * 1e-3)
        @test 0.75 <= rise / (0.5 * 9.81 * (balance / 8e-3 - 1) * 0.012^2) <= 1.0
        @test_throws ArgumentError FreeSurfaceSimulation(grid, tube, liquid_below_level(3, 8e-3); fluids=TEST_WATER_AIR, contact_angle_deg=45)
        @test_throws ArgumentError FreeSurfaceSimulation(grid, tube, liquid_below_level(3, 8e-3); fluids=TEST_WATER_AIR, surface_tension=0.07, contact_angle_deg=0)
    end

    @testset "떠 있는 몸: 부피와 관성, 자세" begin
        ball = FloatingBody(Sphere((0.5, 0.5, 0.5), 0.125); density=100.0)
        @test ball.volume ≈ 4 / 3 * pi * 0.125^3 rtol = 1e-3
        @test ball.inertia[1, 1] ≈ 0.4 * ball.mass * 0.125^2 rtol = 2e-3
        block = FloatingBody(Box((0.0, 0.0, 0.0), (0.4, 0.2, 0.1)); mass=6.0, center_of_mass=(0.0, 0.0, -0.02))
        @test block.inertia[1, 1] ≈ 6.0 * ((0.2^2 + 0.1^2) / 12 + 0.02^2) rtol = 2e-3
        block.angular_velocity = (0.0, 0.0, pi / 2)
        for n in 1:10
            NuriFlow3D.advance_body!(block, 0.1)
        end
        @test rotation_vector_deg(block)[3] ≈ 90.0 atol = 1e-9
        placed = NuriFlow3D.current_shape(block)
        @test signed_distance(placed, (0.0, 0.2, 0.0)) ≈ 0.0 atol = 1e-12
        @test bounding_box(placed).hi[2] ≈ 0.2 atol = 1e-12
        @test_throws ArgumentError FloatingBody(Sphere((0.0, 0.0, 0.0), 1.0))
        @test_throws ArgumentError FloatingBody(Sphere((0.0, 0.0, 0.0), 1.0); density=1.0, mass=1.0)
        @test_throws ArgumentError FloatingBody(Sphere((0.0, 0.0, 0.0), 1.0); density=1.0, free=("up",))
    end

    @testset "떠 있는 몸: 축에 매인 몸은 물리 진자로 흔들린다" begin
        size = (0.1, 0.05, 0.4)
        hanging = FloatingBody(Box((0.0, 0.0, -0.2), size); density=1000.0, free=("y", "ry"), pivot=(0.0, 0.0, 0.0),
                               velocity=(0.0, 0.3, 0.0), angular_velocity=(0.0, 0.2, 0.0))
        dt = 1e-4
        crossings = Float64[]
        for n in 1:20000
            angle = rotation_vector_deg(hanging)[2]
            hanging.inverse_mass = NuriFlow3D.free_inverse_mass(hanging)
            NuriFlow3D.push_body!(hanging, (0.0, 0.0, -9.81), dt)
            NuriFlow3D.advance_body!(hanging, dt)
            if angle > 0 && rotation_vector_deg(hanging)[2] <= 0
                push!(crossings, n * dt)
            end
        end
        # 축 둘레 관성 / (질량 × 거리): (a² + c²)/12 + l²
        expected = 2 * pi * sqrt(((size[1]^2 + size[3]^2) / 12 + 0.2^2) / (9.81 * 0.2))
        @test crossings[2] - crossings[1] ≈ expected rtol = 2e-3
        # 축에서 무게 중심까지의 거리는 그대로고, 축은 y 방향으로만 미끄러진다.
        @test hypot(hanging.position[1], hanging.position[3]) ≈ 0.2 rtol = 1e-9
        @test hanging.position[2] ≈ 0.3 * 2.0 rtol = 1e-6
    end

    @testset "떠 있는 몸: 물에 잠긴 가벼운 공의 처음 가속도" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 32, (32, 32, 32))
        ball = FloatingBody(Sphere((0.5, 0.5, 0.5), 0.125); density=100.0)
        simulation = FreeSurfaceSimulation(grid, slip_box(), (center, h) -> 1.0; fluids=TEST_WATER_AIR, floating=ball)
        for n in 1:5
            step!(simulation; dt=1e-3)
        end
        # 부가 질량 계수: 부피가 같은 공 모양 용기 안의 공, C = (1 + 2c)/(2(1 − c)), c = 부피 비율
        filling = 4 / 3 * pi * 0.125^3
        added = 1000.0 * (1 + 2 * filling) / (2 * (1 - filling))
        expected = 9.81 * (1000.0 - 100.0) / (100.0 + added)
        @test ball.velocity[3] / (simulation.time + simulation.velocity_lead) ≈ expected rtol = 0.05
        @test abs(ball.velocity[1]) < 1e-3 * ball.velocity[3]
        @test max_divergence(simulation) < 1e-4
    end

    @testset "떠 있는 몸: 잠긴 깊이와 물 부피" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 24, (24, 24, 24))
        # 이론 위치 (중심 = 수면)에서 놓으면 그대로 떠 있다. 바닥이 칸 경계와 맞지 않아도 된다.
        for level in (0.47, 0.483)
            block = FloatingBody(Box((0.5, 0.5, level), (0.3, 0.3, 0.2)); density=500.0)
            simulation = FreeSurfaceSimulation(grid, slip_box(), liquid_below_level(3, level); fluids=TEST_WATER_AIR, floating=block)
            heights = Float64[]
            while simulation.time < 1.5
                step!(simulation)
                push!(heights, block.position[3])
            end
            @test maximum(abs.(heights .- level)) < 0.03 * 0.1
            @test maximum(abs, rotation_vector_deg(block)) < 0.1
        end
        # 3 cm 위에서 놓는다: 물 부피는 그대로이고 평균 높이는 이론값이다.
        block = FloatingBody(Box((0.5, 0.5, 0.5), (0.3, 0.3, 0.2)); density=500.0)
        simulation = FreeSurfaceSimulation(grid, slip_box(), liquid_below_level(3, 0.47); fluids=TEST_WATER_AIR, floating=block)
        start = outer_liquid_volume(simulation)
        lowest = 1.0
        while simulation.time < 1.5
            step!(simulation)
            lowest = min(lowest, block.position[3])
        end
        @test outer_liquid_volume(simulation) ≈ start rtol = 1e-6
        @test all(-1e-6 .< simulation.fraction .< 1 + 1e-6)
        @test 0.44 < lowest < 0.4727
    end

    @testset "떠 있는 몸: 기울인 상자의 복원 모멘트" begin
        # 정수압 이론: 물에 잠긴 단면 (사다리꼴)의 부력 중심에서 바로 구한다.
        angle = deg2rad(10.0)
        width, height, length_y = 0.4, 0.2, 0.3
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 32, (32, 32, 32))
        block = FloatingBody(Box((0.5, 0.5, 0.5), (width, length_y, height)); density=500.0, free=())
        block.rotation = [cos(angle) 0.0 sin(angle); 0.0 1.0 0.0; -sin(angle) 0.0 cos(angle)]
        simulation = FreeSurfaceSimulation(grid, slip_box(), liquid_below_level(3, 0.5); fluids=TEST_WATER_AIR, floating=block)
        for n in 1:20
            step!(simulation)
        end
        slope = tan(angle)
        area = width * height / 2
        along = width^3 * slope / 12 / area
        deep = -(height^2 / 4 * width / 2 - width^3 * slope^2 / 24) / area
        arm = along * cos(angle) + deep * sin(angle)
        buoyancy = 1000.0 * 9.81 * area * length_y
        @test block.force[3] ≈ buoyancy rtol = 0.03
        @test block.moment[2] ≈ -buoyancy * arm rtol = 0.05
        @test body_displacement(block) == (0.0, 0.0, 0.0)
    end

    @testset "여러 스레드 층 나누기와 시간 간격 한계" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 8, (8, 8, 8))
        simulation = FreeSurfaceSimulation(grid, slip_box(), liquid_below_level(3, 0.5); fluids=TEST_WATER_AIR)
        @test stable_time_step(simulation) ≈ 0.5 * sqrt(grid.h / 9.81)
        sticky = FluidPair(1000.0, 1.2, 100.0, 1.8e-5)
        viscous = FreeSurfaceSimulation(grid, slip_box(), liquid_below_level(3, 0.5); fluids=sticky)
        # 물 속 면: 감쇠율 = 2 (1 + 1 + 2) ν/h²
        @test stable_time_step(viscous) <= 0.5 / (8 * 0.1 / grid.h^2) * (1 + 1e-9)
    end

    @testset "규칙파: 분산식과 2차 파의 속도장" begin
        wave = StokesWave(height=0.04, period=1.2, still_level=0.5, bottom=0.0)
        k = 2 * pi / wave_length(wave)
        @test 9.81 * k * tanh(k * 0.5) ≈ (2 * pi / 1.2)^2 rtol = 1e-12
        # 깊은 물: L = g T²/(2π)
        @test wave_length(StokesWave(height=0.01, period=0.5, still_level=5.0, bottom=0.0)) ≈ 9.81 * 0.25 / (2 * pi) rtol = 1e-9
        # 다 자란 뒤 마루와 골의 차이는 H이고, 속도장은 발산이 0이며 바닥을 뚫지 않는다.
        levels = [NuriFlow3D.surface_level(wave, x, 10.0) for x in range(0, wave_length(wave); length=2001)]
        @test maximum(levels) - minimum(levels) ≈ 0.04 rtol = 1e-5
        speed(x, z) = NuriFlow3D.wave_velocity(wave, x, z, 10.0)
        d = 1e-5
        divergence = (speed(0.3 + d, 0.4)[1] - speed(0.3 - d, 0.4)[1] + speed(0.3, 0.4 + d)[2] - speed(0.3, 0.4 - d)[2]) / (2 * d)
        @test abs(divergence) < 1e-6
        @test speed(0.3, 0.0)[2] == 0
        # 수면의 물은 수면과 함께 오르내린다 (1차 항까지): 멈춘 물 높이에서 w ≈ ∂η/∂t.
        small = StokesWave(height=1e-4, period=1.2, still_level=0.5, bottom=0.0)
        rise = (NuriFlow3D.surface_level(small, 0.3, 10.0 + d) - NuriFlow3D.surface_level(small, 0.3, 10.0 - d)) / (2 * d)
        @test NuriFlow3D.wave_velocity(small, 0.3, 0.5, 10.0)[2] ≈ rise rtol = 1e-2
        @test_throws ArgumentError StokesWave(height=0.4, period=1.0, still_level=0.5, bottom=0.0)
        @test_throws ArgumentError StokesWave(height=0.01, period=1.0, still_level=0.0, bottom=0.5)
    end

    @testset "완화 구역: 멈춘 물, 물 높이, 물 부피 수지" begin
        slip = SlipBC()
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 16, (32, 4, 16))
        absorbing = DomainBoundaries((slip, slip, slip), (AbsorbingBC(0.53, 1.0, 1.0), slip, slip))
        still = FreeSurfaceSimulation(grid, absorbing, liquid_below_level(3, 0.53); fluids=TEST_WATER_AIR)
        for n in 1:20
            step!(still)
        end
        @test maximum(abs, still.u) < 1e-6
        # 물이 높게 시작하면 구역이 남는 물을 뺀다. 부피 변화는 나간 물과 같다.
        high = FreeSurfaceSimulation(grid, absorbing, liquid_below_level(3, 0.6); fluids=TEST_WATER_AIR)
        start = liquid_volume(high)
        while high.time < 4.0
            step!(high)
        end
        @test liquid_volume(high) - start ≈ high.entered_volume - high.left_volume atol = 1e-6 * start
        @test abs(liquid_volume(high) / (2.0 * 0.25) - 0.53) < 0.01
        # 중력이 +z이면 물은 위쪽 벽에 붙는다. 거꾸로 세운 문제는 같은 답을 준다.
        upside = DomainBoundaries((slip, slip, slip), (AbsorbingBC(0.53 - 1.0, 1.0, 1.0), slip, slip))
        flipped = FreeSurfaceSimulation(grid, upside, (center, h) -> clamp((0.6 - (1.0 - center[3])) / h + 0.5, 0.0, 1.0);
                                        fluids=TEST_WATER_AIR, gravity=(0.0, 0.0, 9.81))
        while flipped.time < 4.0
            step!(flipped)
        end
        @test liquid_volume(flipped) ≈ liquid_volume(high) rtol = 1e-3
        wave = StokesWave(height=0.05, period=1.0, still_level=0.5, bottom=0.0)
        @test_throws ArgumentError FreeSurfaceSimulation(grid, DomainBoundaries((WaveBC(wave), slip, slip), (slip, slip, slip)),
                                                         liquid_below_level(3, 0.5); fluids=TEST_WATER_AIR)
        @test_throws ArgumentError FreeSurfaceSimulation(grid, DomainBoundaries((slip, slip, AbsorbingBC(0.5, 0.5, 1.0)), (slip, slip, slip)),
                                                         liquid_below_level(3, 0.5); fluids=TEST_WATER_AIR)
    end

    @testset "잘못된 입력" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 8, (8, 8, 8))
        water = liquid_below_level(3, 0.5)
        outflow = DomainBoundaries((SlipBC(), SlipBC(), SlipBC()), (OutflowBC(), SlipBC(), SlipBC()))
        @test_throws ArgumentError FreeSurfaceSimulation(grid, outflow, water; fluids=TEST_WATER_AIR)
        @test_throws ArgumentError FreeSurfaceSimulation(grid, slip_box(), water; fluids=TEST_WATER_AIR, cfl=0.8)
        @test_throws ArgumentError FreeSurfaceSimulation(grid, slip_box(), water; fluids=FluidPair(1.0, 2.0, 1.0, 1.0))
        inlet = DomainBoundaries((VelocityBC((1.0, 0.0, 0.0)), SlipBC(), SlipBC()), (SlipBC(), SlipBC(), SlipBC()))
        @test_throws ArgumentError FreeSurfaceSimulation(grid, inlet, water; fluids=TEST_WATER_AIR)
    end

    @testset "케이스 파일: 자동 설정, 기록, 장면" begin
        table(pairs...) = Dict{String, Any}(pairs...)
        mktempdir() do folder
            params = table(
                "domain" => table("lower" => [0.0, 0.0, 0.0], "upper" => [0.8, 0.2, 0.4]),
                "free_surface" => table("shapes" => Any[table("type" => "box", "center" => [0.1, 0.1, 0.1], "size" => [0.2, 0.4, 0.2])]),
                "geometry" => table("shapes" => Any[table("type" => "box", "center" => [0.5, 0.1, 0.05], "size" => [0.1, 0.1, 0.1])]),
                "grid" => table("cell_size" => 0.025),
                "time" => table("end_time" => 0.3),
                "report" => table("front_axis" => "x", "gauges" => Any[table("name" => "G", "point" => [0.1, 0.1, 0.0])],
                                  "probes" => Any[table("name" => "P", "point" => [0.42, 0.1, 0.03])]),
                "output" => table("vtk" => "dam.vtk", "vtk_interval" => 0.1, "history" => "dam.csv"))
            result = NuriFlow3D.run_flow3d(params; base_directory=folder)
            report = Dict(result.report)
            @test abs(report["liquid_volume_relative_change"]) < 1e-6
            @test report["front_m"] > 0.4
            @test report["P_pressure_Pa_peak"] > 100
            @test report["body_force_x_N_peak"] > 0
            @test isfile(joinpath(folder, "dam.vtk"))
            @test isfile(joinpath(folder, "dam_0003.vtk"))
            @test occursin("SCALARS liquid_fraction", read(joinpath(folder, "dam.vtk"), String))
            @test startswith(readline(joinpath(folder, "dam.csv")), "time_s,liquid_volume_m3")
            names = [decision.name for decision in result.decisions]
            @test "free_surface.surface_tension" in names
            @test "fluid.density" in names
            summary = NuriFlow3D.flow3d_summary(result)
            @test occursin("Transient", summary)
            # 자동 칸 크기: 물 깊이 0.2 m에 칸 16개보다 장애물 (0.1 m에 칸 8개)과 영역 (0.2 m에 칸 32개)이 가늘다.
            h, reason = NuriFlow3D.automatic_free_surface_cell_size(nothing, [0.8, 0.2, 0.4], 0.05)
            @test h ≈ 0.05 / 16
            @test occursin("물 깊이", reason)
        end
        # 빈 수조에 창으로 물 채우기: 위쪽 면은 자동으로 열리고 유량을 맞춘다.
        fill_table = table("domain" => table("lower" => [0.0, 0.0, 0.0], "upper" => [0.4, 0.2, 0.4]),
                           "free_surface" => table(), "grid" => table("cell_size" => 0.025), "time" => table("end_time" => 0.4),
                           "boundary" => table("x_min" => table("type" => "liquid_inflow", "flow_rate" => 0.002,
                                                                "window" => Any[[0.0, 0.05, 0.2], [0.0, 0.15, 0.3]])))
        filled = NuriFlow3D.run_flow3d(fill_table)
        filled_report = Dict(filled.report)
        @test filled_report["liquid_volume_m3"] ≈ 0.002 * 0.4 rtol = 1e-6
        @test filled_report["liquid_inflow_m3_s"] ≈ 0.002 rtol = 1e-6
        @test abs(filled_report["liquid_balance_error"]) < 1e-6
        @test "boundary.z_max" in [decision.name for decision in filled.decisions]
        # 수면을 따라가는 유입: 물이 차오르면 창이 함께 높아지고 유량은 그대로다.
        inlet = table("type" => "liquid_inflow", "flow_rate" => 0.01, "follow_surface" => true)
        rising_table = merge(fill_table, table("free_surface" => table("level" => 0.1), "boundary" => table("x_min" => inlet)))
        rising = NuriFlow3D.run_flow3d(rising_table)
        window = rising.simulation.boundaries.lower[1]
        @test window.window_upper[3] ≈ 0.15 atol = 0.02
        @test window.speed * window.window_upper[3] * 0.2 ≈ 0.01 rtol = 1e-9
        @test Dict(rising.report)["liquid_volume_m3"] ≈ 0.1 * 0.08 + 0.01 * 0.4 rtol = 1e-3
        inlet["level"] = 0.1
        @test_throws ArgumentError NuriFlow3D.run_flow3d(rising_table)
        delete!(inlet, "level")
        inlet["velocity"] = pop!(inlet, "flow_rate")
        @test_throws ArgumentError NuriFlow3D.run_flow3d(rising_table)
        fill_table["boundary"]["x_min"]["level"] = 0.3
        @test_throws ArgumentError NuriFlow3D.run_flow3d(fill_table)
        # 물 도형마다 처음 속도: 겹치지 않는 바닥 물은 멈춰 있고 물방울만 떨어진다. 운동 에너지는 m v²/2다.
        shapes = Any[table("type" => "box", "center" => [0.0, 0.0, 0.0], "size" => [2.0, 2.0, 0.4]),
                     table("type" => "box", "center" => [0.5, 0.5, 0.6], "size" => [0.2, 0.2, 0.2], "velocity" => [0.0, 0.0, -2.0])]
        velocity = NuriFlow3D.initial_liquid_velocity(table("shapes" => shapes), ".", 0.05)
        @test velocity((0.5, 0.5, 0.6)) == (0.0, 0.0, -2.0)
        @test velocity((0.5, 0.5, 0.1)) == (0.0, 0.0, 0.0)
        @test velocity((0.5, 0.5, 0.72)) == (0.0, 0.0, -2.0)
        @test velocity((0.5, 0.5, 0.8)) == (0.0, 0.0, 0.0)
        falling = NuriFlow3D.run_flow3d(table("domain" => table("lower" => [0.0, 0.0, 0.0], "upper" => [1.0, 1.0, 1.0]),
                                              "free_surface" => table("shapes" => shapes, "gravity" => [0.0, 0.0, -1e-6]),
                                              "grid" => table("cell_size" => 0.05), "time" => table("end_time" => 0.01)))
        @test Dict(falling.report)["kinetic_energy_J"] ≈ 0.5 * 1000 * 0.2^3 * 2.0^2 rtol = 0.05
        shapes[2]["velocity"] = [0.0, -2.0]
        @test_throws ArgumentError NuriFlow3D.initial_liquid_velocity(table("shapes" => shapes), ".", 0.05)
        # 파도 수조: 물 높이, 구역 길이, 흡수 주기, 위쪽 열린 경계, 칸 크기를 저절로 정한다.
        tank(length) = table("domain" => table("lower" => [0.0, 0.0, 0.0], "upper" => [length, 0.1, 0.5]),
                             "free_surface" => table("level" => 0.3), "time" => table("end_time" => 0.2),
                             "boundary" => table("x_min" => table("type" => "wave", "height" => 0.05, "period" => 0.8), "x_max" => "absorb",
                                                 "y_min" => "slip", "y_max" => "slip"))
        waves = NuriFlow3D.run_flow3d(tank(2.4))
        chosen = Dict(decision.name => decision.value for decision in waves.decisions)
        @test chosen["boundary.x_min.zone_length"] ≈ chosen["boundary.x_max.zone_length"] rtol = 1e-12
        @test 0.8 < chosen["boundary.x_min.zone_length"] < 1.0
        @test chosen["boundary.z_max"] == "open"
        @test waves.simulation.grid.h <= 0.025
        @test abs(Dict(waves.report)["liquid_balance_error"]) < 1e-6
        @test_throws ArgumentError NuriFlow3D.run_flow3d(tank(1.5))
        crowded = tank(2.4)
        crowded["geometry"] = table("shapes" => Any[table("type" => "box", "center" => [0.5, 0.05, 0.1], "size" => [0.1, 0.05, 0.1])])
        @test_throws ArgumentError NuriFlow3D.run_flow3d(crowded)
        both = table("domain" => table("lower" => [0.0, 0.0, 0.0], "upper" => [1.0, 1.0, 1.0]),
                     "free_surface" => table("level" => 0.5, "shapes" => Any[]))
        @test_throws ArgumentError NuriFlow3D.run_flow3d(both)
        moving = table("domain" => table("lower" => [0.0, 0.0, 0.0], "upper" => [1.0, 1.0, 1.0]),
                       "free_surface" => table("level" => 0.5), "motion" => table("velocity" => [1.0, 0.0, 0.0]))
        @test_throws ArgumentError NuriFlow3D.run_flow3d(moving)
        # 떠 있는 몸: 자동으로 잰 질량을 적고, 경계에 닿으면 그때까지의 결과를 남긴다.
        float_table = table("domain" => table("lower" => [0.0, 0.0, 0.0], "upper" => [0.6, 0.6, 0.6]),
                            "free_surface" => table("level" => 0.3), "grid" => table("cell_size" => 0.05), "time" => table("end_time" => 0.2),
                            "floating" => table("density" => 500.0, "shapes" => Any[table("type" => "box", "center" => [0.3, 0.3, 0.35], "size" => [0.2, 0.2, 0.2])]))
        floated = NuriFlow3D.run_flow3d(float_table)
        floated_report = Dict(floated.report)
        @test floated_report["floating_position_z_m"] < 0.35
        @test abs(floated_report["liquid_volume_relative_change"]) < 1e-6
        @test "floating.mass" in [decision.name for decision in floated.decisions]
        float_table["floating"]["density"] = 20000.0
        float_table["time"]["end_time"] = 5.0
        sunk = NuriFlow3D.run_flow3d(float_table)
        @test sunk.simulation.time < 5.0
        @test "time.stopped" in [decision.name for decision in sunk.decisions]
        float_table["floating"]["mass"] = 1.0
        @test_throws ArgumentError NuriFlow3D.run_flow3d(float_table)
        # 작은 크기에서는 표면 장력을 켜고, 큰 수조에서는 끈다. 사용자가 정한 값은 그대로 쓴다.
        log = NuriFlow3D.NuriCore.DecisionLog()
        @test NuriFlow3D.decide_surface_tension!(log, table(), TEST_WATER_AIR, 9.81, 0.005) == 0.072
        @test NuriFlow3D.decide_surface_tension!(log, table(), TEST_WATER_AIR, 9.81, 0.5) == 0.0
        @test NuriFlow3D.decide_surface_tension!(log, table("surface_tension" => 0.03), TEST_WATER_AIR, 9.81, 0.5) == 0.03
        @test occursin("Bond", first(log).reason)
    end
end
