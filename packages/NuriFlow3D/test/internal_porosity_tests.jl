# 내부 유동의 다공질 구역 시험: 비스듬한 구역이 칸과 겹치는 부피, 저항의 해석해, 방향이 기울어진 저항의 압력 기울기, 케이스 파일의 오류.
@testset "내부 유동의 다공질 구역" begin
    root = normpath(joinpath(@__DIR__, "..", "..", ".."))
    table(pairs...) = Dict{String, Any}(pairs...)
    tilted = (direction=(1.0, 1.0, 0.0), side=(-1.0, 1.0, 0.0))

    @testset "구역" begin
        zone = TiltedPorousZone((0, 0, 0), (0.3, 0.2, 0.1), (1, 2, 3), (4, 5, 6); origin=(0.1, 0.0, 0.0), tilted...)
        @test all(zone.axes[a][b] ≈ ((sqrt(0.5), sqrt(0.5), 0.0), (-sqrt(0.5), sqrt(0.5), 0.0), (0.0, 0.0, 1.0))[a][b] for a in 1:3, b in 1:3)
        h = 0.02
        volume = sum(NuriFlow3D.zone_share(zone, (x, y, z), h) for x in -0.2:h:0.5, y in -0.2:h:0.5, z in -0.09:h:0.2) * h^3
        @test volume ≈ 0.3 * 0.2 * 0.1 rtol = 0.02
        # u = (1 + dt R)⁻¹ u₀를 구역의 축에서 푼 값
        found = NuriFlow3D.resisted_velocity(zone, 0.5, 2.0, (1.0, 0.0, 0.0), 1.0)
        along, across = sqrt(0.5) / (1 + 2 * (0.5 * 1 + 4 / 2)), -sqrt(0.5) / (1 + 2 * (0.5 * 2 + 5 / 2))
        @test collect(found) ≈ [sqrt(0.5) * (along - across), sqrt(0.5) * (along + across), 0.0]
        # 비스듬한 구역에서만 센 저항을 줄인다.
        strong(; changes...) = NuriFlow3D.resistance_rates(TiltedPorousZone((0, 0, 0), (0.5, 1, 1), (1, 1e6, 10); changes...), 1.0, 2.0)
        @test strong() == (1.0, 1e6, 10.0)
        @test strong(; tilted...) == (1.0, 50 * (1 + 2 / 0.5), 10.0)
        @test_throws ArgumentError TiltedPorousZone((0, 0, 0), (1, 1, 1), (1, 1, 1); direction=(0, 0, 0))
        @test_throws ArgumentError TiltedPorousZone((0, 0, 0), (1, 1, 1), (1, 1, 1); direction=(1, 1, 0))
    end

    # 마찰이 없는 길이 350 mm의 네모 관. 속도 1 m/s로 고르게 들어온다. 벽이 하나는 있어야 하므로 위쪽 벽은 같은 속도로 움직인다.
    duct(porous; changes...) = merge(table("fluid" => table("viscosity" => 1e-3, "density" => 2.0),
        "geometry" => table("step" => "examples/openfoam_tutorials/shapes/straight_duct.step"),
        "symmetry" => table("faces" => ["flow.side.bottom", "flow.start", "flow.end"]),
        "wall" => Any[table("faces" => ["flow.side.top"], "velocity" => [1.0, 0.0, 0.0])],
        "port" => Any[table("name" => "in", "faces" => ["flow.side.inlet"], "type" => "inflow", "velocity" => 1.0, "profile" => "uniform"),
                      table("name" => "out", "faces" => ["flow.side.outlet"], "type" => "pressure")],
        "porous" => Any[porous], "turbulence" => table("model" => "none"), "grid" => table("cell_size" => 0.01)),
        table((String(key) => value for (key, value) in changes)...))
    block = table("lower" => [0.0, -0.1, -0.1], "upper" => [0.1, 0.1, 0.1], "darcy" => [1e5, 1e8, 1e8], "forchheimer" => [20.0, 0.0, 0.0])

    @testset "압력 강하의 해석해" begin
        result = run_flow3d(duct(block); base_directory=root)
        # Δp = ρ (ν D u + F u²/2) L
        @test result.run_status.steady
        @test Dict(result.report)["pressure_drop_in_to_out_Pa"] ≈ 2.0 * (1e-3 * 1e5 + 20 / 2) * 0.1 rtol = 1e-3
    end

    @testset "관에 비스듬한 저항" begin
        # 관이 흐름의 방향을 정하므로 가운데의 압력 기울기는 ρ ν (D₁ cos² + D₂ sin²) u이고, 관을 가로질러서도 기울기가 생긴다.
        slanted = table("lower" => [-1.0, -1.0, -1.0], "upper" => [1.0, 1.0, 1.0], "darcy" => [1e5, 3e5, 1e5], "direction" => [cos(pi / 6), sin(pi / 6), 0.0],
                        "side" => [-sin(pi / 6), cos(pi / 6), 0.0])
        simulation = run_flow3d(duct(slanted); base_directory=root).simulation
        pressure(x, y) = simulation.density * NuriFlow3D.pressure_at(simulation, (x, y, 0.025))
        along = (pressure(-0.045, 0.025) - pressure(0.055, 0.025)) / 0.1
        across = (pressure(0.0, 0.005) - pressure(0.0, 0.045)) / 0.04
        @test along ≈ 2.0 * 1e-3 * (1e5 * 0.75 + 3e5 * 0.25) rtol = 0.01
        @test across ≈ 2.0 * 1e-3 * (1e5 - 3e5) * cos(pi / 6) * sin(pi / 6) rtol = 0.02
    end

    @testset "케이스 파일의 오류" begin
        fails(porous; changes...) = @test_throws ArgumentError run_flow3d(duct(porous; changes...); base_directory=root)
        without(name) = filter(entry -> first(entry) != name, block)
        fails(without("lower"))
        fails(filter(entry -> first(entry) ∉ ("darcy", "forchheimer"), block))
        fails(merge(block, table("angle" => 45)))
        fails(merge(block, table("lower" => [5.0, 5.0, 5.0], "upper" => [6.0, 6.0, 6.0])))
        fails(block; grid=table("type" => "octree", "cell_size" => 0.01))
    end
end
