# 상자 유동의 변하는 점성과 다공질 구역, 점성이 큰 흐름의 압력: 통로 흐름의 정확해, Darcy–Forchheimer 식, 케이스 파일의 오류.
const CHANNEL_WALL = VelocityBC((0.0, 0.0, 0.0))
const CHANNEL_INFLOW = VelocityBC((1.0, 0.0, 0.0))

# 높이 1 m, 평균 속도 1 m/s인 2D 통로의 정상 흐름.
function channel_flow(cells; length_m=3, end_time=1.0, options...)
    grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / cells, (length_m * cells, cells, 2))
    boundaries = DomainBoundaries((CHANNEL_INFLOW, CHANNEL_WALL, SlipBC()), (OutflowBC(), CHANNEL_WALL, SlipBC()))
    simulation = FlowSimulation(grid, boundaries; reference_velocity=1.0, initial_velocity=(1.0, 0.0, 0.0), scheme=CentralScheme(), options...)
    run_until_steady!(simulation; end_time=end_time, steady_tolerance=1e-4)
    return simulation
end

pressure_slope(simulation, z) = pressure_at(simulation, (1.5, 0.5, z)) - pressure_at(simulation, (2.5, 0.5, z))

@testset "변하는 점성과 다공질 구역" begin
    @testset "점성의 식" begin
        cross = CrossViscosity(0.01, 10.0, 0.4, 3.0)
        @test cross(0.0) ≈ 0.01
        @test cross(2.5) ≈ 5.005
        @test cross(1e6) ≈ 10.0
        carreau = CarreauViscosity(1.0, 0.1, 2.0, 0.5)
        @test carreau(0.0) == 1.0
        @test carreau(1.0) ≈ 0.1 + 0.9 * 5^(-0.25)
        power = PowerLawViscosity(2.0, 0.5, 0.1, 5.0)
        @test power(0.0) == 5.0
        @test power(4.0) ≈ 1.0
        @test power(1e6) == 0.1
        plastic = HerschelBulkleyViscosity(10.0, 3.0, 2.0, 1.0)
        @test plastic(0.0) == 10.0
        @test plastic(3.0) ≈ 3.0
    end

    @testset "통로 흐름의 압력: 일정한 점성에서 12 ν U / H²" begin
        # 투영 뒤에 벽의 유령 칸을 다시 채우지 않으면 압력이 3.5 % (칸 8개), 7 % (칸 16개) 커진다.
        simulation = channel_flow(8; nu=0.5)
        @test pressure_slope(simulation, 0.125) ≈ 6.0 rtol = 0.035
        # 정상 해는 시간 간격과 무관하다.
        settled = pressure_slope(simulation, 0.125)
        for n in 1:400
            step!(simulation; dt=stable_time_step(simulation) / 4)
        end
        @test pressure_slope(simulation, 0.125) ≈ settled rtol = 1e-4
    end

    @testset "통로 흐름: 멱함수 유체의 정확해" begin
        # u = U (2n+1)/(n+1) (1 − |2y/H − 1|^((n+1)/n)),  Δp/L = 2 k (2 (2n+1) U / (n H))^n / H
        consistency, exponent = 0.5, 1.5
        simulation = channel_flow(16; nu=1.0, viscosity_model=PowerLawViscosity(consistency, exponent, 1e-3, 10.0), end_time=0.3)
        exact_speed(y) = (2 * exponent + 1) / (exponent + 1) * (1 - abs(2 * y - 1)^((exponent + 1) / exponent))
        for y in (0.09375, 0.28125, 0.53125)
            @test velocity_at(simulation, (2.0, y, 0.0625))[1] ≈ exact_speed(y) atol = 0.01
        end
        @test pressure_slope(simulation, 0.0625) ≈ 2 * consistency * (2 * (2 * exponent + 1) / exponent)^exponent rtol = 0.015
    end

    @testset "점성이 일정한 식은 일정한 점성과 같은 답을 낸다" begin
        constant = channel_flow(8; nu=0.5, end_time=0.2)
        modelled = channel_flow(8; nu=0.5, viscosity_model=PowerLawViscosity(0.5, 1.0, 1e-3, 10.0), end_time=0.2)
        for x in (0.6, 1.5, 2.5)
            @test velocity_at(modelled, (x, 0.3, 0.125))[1] ≈ velocity_at(constant, (x, 0.3, 0.125))[1] rtol = 2e-3
        end
    end

    @testset "다공질 구역: Δp = ρ (ν D U + F U²/2) L" begin
        # 구역의 끝이 칸 면과 맞지 않아도 (1.03~2.2 m) 압력 강하와 힘이 맞는다.
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.125, (32, 8, 2))
        zone = PorousZone((1.03, -1.0, -1.0), (2.2, 2.0, 2.0), (50.0, 50.0, 50.0), (4.0, 4.0, 4.0))
        simulation = FlowSimulation(grid, DomainBoundaries((CHANNEL_INFLOW, SlipBC(), SlipBC()), (OutflowBC(), SlipBC(), SlipBC()));
                                    nu=0.1, density=2.0, porous_zones=[zone], initial_velocity=(1.0, 0.0, 0.0))
        run_until_steady!(simulation; end_time=2.0)
        drop = pressure_at(simulation, (0.5, 0.5, 0.1)) - pressure_at(simulation, (3.0, 0.5, 0.1))
        @test drop ≈ (0.1 * 50 + 4 / 2) * 1.17 rtol = 1e-5
        force = porous_force(simulation, 1)
        @test force[1] ≈ 2.0 * 7.0 * 1.17 * 0.25 rtol = 1e-5
        @test abs(force[2]) < 1e-5
        @test_throws ArgumentError PorousZone((0, 0, 0), (0, 1, 1), (1, 1, 1))
        @test_throws ArgumentError PorousZone((0, 0, 0), (1, 1, 1), (-1, 1, 1))
        @test_throws ArgumentError FlowSimulation(grid, simulation.boundaries; nu=0.1, porous_zones=[PorousZone((9, 0, 0), (10, 1, 1), (1, 1, 1))])
    end

    @testset "케이스 파일" begin
        table(pairs...) = Dict{String, Any}(pairs...)
        base = table("domain" => table("lower" => [0.0, 0.0, 0.0], "upper" => [2.0, 1.0, 0.25]),
                     "boundary" => table("x_min" => table("type" => "inflow", "velocity" => [1.0, 0.0, 0.0]), "x_max" => "outflow",
                                         "y_min" => "slip", "y_max" => "slip", "z_min" => "slip", "z_max" => "slip"),
                     "grid" => table("cell_size" => 0.125), "time" => table("end_time" => 0.5))
        porous = table("name" => "filter", "lower" => [0.5, -1.0, -1.0], "upper" => [1.0, 2.0, 1.0], "darcy" => [100.0, 100.0, 100.0])
        carreau = table("type" => "carreau", "zero_shear" => 0.1, "infinite_shear" => 0.01, "time_constant" => 1.0, "exponent" => 0.5)
        result = run_flow3d(merge(base, table("fluid" => table("viscosity" => 0.1, "density" => 3.0), "porous" => Any[porous])))
        @test Dict(result.report)["filter_force_x_N"] ≈ 3.0 * 0.1 * 100 * 0.5 * 0.25 rtol = 1e-4
        thinning = run_flow3d(merge(base, table("fluid" => table("viscosity" => 0.01), "viscosity_model" => carreau)))
        @test thinning.simulation.viscosity.model == CarreauViscosity(0.1, 0.01, 1.0, 0.5)

        fails(changes...) = @test_throws ArgumentError run_flow3d(merge(base, table("fluid" => table("viscosity" => 0.1)), table(changes...)))
        fails("viscosity_model" => table("type" => "magic"))
        fails("viscosity_model" => table("type" => "cross", "zero_shear" => 0.1))
        fails("viscosity_model" => merge(carreau, table("zero_shear" => -0.1)))
        fails("viscosity_model" => merge(carreau, table("yield_stress" => 0.1)))
        fails("viscosity_model" => table("type" => "power_law", "consistency" => 1.0, "exponent" => 0.5, "minimum" => 2.0, "maximum" => 1.0))
        fails("porous" => Any[table("lower" => [0.0, 0.0, 0.0], "upper" => [1.0, 1.0, 1.0])])
        fails("porous" => Any[table("darcy" => [1.0, 1.0, 1.0])])
        fails("porous" => Any[porous], "grid" => table("type" => "octree", "cell_size" => 0.125))
        fails("viscosity_model" => carreau, "free_surface" => table())
        # 몸의 힘을 재는 상자에 다공질 구역이 걸치면 힘이 섞이므로 멈춘다.
        body = table("shapes" => Any[table("type" => "box", "center" => [0.75, 0.5, 0.0], "size" => [0.25, 0.25, 2.0])])
        fails("porous" => Any[porous], "geometry" => body)
    end
end
