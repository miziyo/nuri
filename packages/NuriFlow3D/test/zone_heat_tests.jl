# 여러 구역의 열전달 시험: 접촉 열저항, 두 층의 전도, 관로 흐름, 닫힌 유체의 자연 대류, 데운 기체의 팽창.

zone_solid(name; k, density=1.0, c=1.0) = ZoneMaterial(name; density=density, conductivity=k, specific_heat=c)

function solve_zones!(flow; end_time)
    while flow.time < end_time
        step!(flow; dt=min(stable_time_step(flow), end_time - flow.time))
    end
    return flow
end

@testset "여러 구역의 열전달" begin
    @testset "두 층의 전도와 접촉 열저항" begin
        # 두께 0.5씩, k = 1과 4, 접촉 열저항 0.2: q = 100 / (0.5/1 + 0.2 + 0.5/4)
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 16, (16, 4, 4))
        flow = ZoneFlow(grid, x -> x[1] < 0.5 ? 1 : 2, [zone_solid("left"; k=1.0), zone_solid("right"; k=4.0)];
                          sides=[ZoneSide(1, :lower, :temperature; value=400), ZoneSide(1, :upper, :temperature; value=300)],
                          contacts=Dict((1, 2) => 0.2), initial_temperature=350.0)
        solve_zones!(flow; end_time=6.0)
        q = 100 / (0.5 + 0.2 + 0.125)
        @test zone_heat_flow(flow, 1, 2) ≈ q * 1 / 16 rtol = 1e-6
        @test zone_heat_flow(flow, 2, 0) ≈ q * 1 / 16 rtol = 1e-6
        @test zone_mean_temperature(flow, 1) ≈ 400 - q * 0.25 rtol = 1e-6
        @test all(==(0), flow.u)
    end

    @testset "비정상 전도: 준 열이 모두 쌓인다" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.125, (8, 4, 4))
        flow = ZoneFlow(grid, x -> x[1] < 0.5 ? 1 : 2, [zone_solid("a"; k=1.0, density=2.0), zone_solid("b"; k=3.0, density=5.0)];
                          sides=[ZoneSide(2, :lower, :heat_flux; zone=1, value=10.0)], initial_temperature=300.0)
        solve_zones!(flow; end_time=0.3)
        stored = 2.0 * 0.125 * (zone_mean_temperature(flow, 1) - 300) + 5.0 * 0.125 * (zone_mean_temperature(flow, 2) - 300)
        @test stored ≈ 10.0 * 0.5 * 0.5 * 0.3 rtol = 1e-10
    end

    @testset "관로: 고체 벽 사이의 층류" begin
        # 폭 H = 0.5의 평행판 관로 (양쪽이 고체, z는 미끄럼): 완전히 발달한 속도의 최댓값은 1.5 U, 압력 기울기는 12 μ U / H²
        liquid = ZoneMaterial("liquid"; density=2.0, conductivity=1e-2, specific_heat=1.0, viscosity=0.1)
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 32, (64, 32, 4))
        flow = ZoneFlow(grid, x -> 0.25 < x[2] < 0.75 ? 1 : 2, [liquid, zone_solid("wall"; k=0.01)];
                          sides=[ZoneSide(1, :lower, :inflow; zone=1, value=1.0, temperature=300), ZoneSide(1, :upper, :outflow; zone=1, temperature=300),
                                 ZoneSide(3, :lower, :slip), ZoneSide(3, :upper, :slip)],
                          gravity=(0.0, 0.0, 0.0), initial_temperature=300.0, initial_velocity=_ -> (1.0, 0.0, 0.0))
        solve_zones!(flow; end_time=4.0)
        profile = [flow.u[50, j, 3, 1] for j in 10:25]
        exact = [1.5 * (1 - ((j - 17.5) / 8)^2) for j in 10:25]
        @test maximum(abs, profile - exact) < 0.01
        slope = (flow.pressure[42, 17, 3] - flow.pressure[58, 17, 3]) / 0.5
        @test slope ≈ 12 * 0.1 / 0.5^2 rtol = 0.01
        @test sum(flow.u[66, 10:25, 2:5, 1]) ≈ sum(flow.u[2, 10:25, 2:5, 1]) rtol = 1e-4
        @test maximum(abs, flow.temperature[2:65, 2:33, 2:5] .- 300) < 1e-9
    end

    @testset "데운 기체: 질량과 열의 균형" begin
        # 관로의 벽이 q를 준다. 나가는 질량 = 들어오는 질량, 나가는 온도 = 300 + Q / (ρ U A c). 온도 비는 약 1.5로 Boussinesq 범위 밖이다.
        # 온도식이 비보존형이라 균형은 칸 크기에 비례해 맞는다 (질량 오차: 이 칸 0.7 %, 절반 칸 0.15 %).
        pressure, mass = 1e5, 0.0289
        gas = ZoneMaterial("gas"; gas_mass=mass, pressure=pressure, conductivity=0.5, specific_heat=1000.0, viscosity=5e-4)
        grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 160, (32, 16, 4))
        inlet_density = pressure * mass / (8.31446261815324 * 300)
        rise = 150.0
        flux = rise * inlet_density * 0.5 * 0.1 * 1000 / (2 * 0.2)
        flow = ZoneFlow(grid, x -> 1, [gas];
                          sides=[ZoneSide(1, :lower, :inflow; value=0.5, temperature=300), ZoneSide(1, :upper, :outflow; temperature=300),
                                 ZoneSide(2, :lower, :heat_flux; value=flux), ZoneSide(2, :upper, :heat_flux; value=flux),
                                 ZoneSide(3, :lower, :slip), ZoneSide(3, :upper, :slip)],
                          gravity=(0.0, 0.0, 0.0), initial_temperature=300.0, initial_velocity=_ -> (0.5, 0.0, 0.0))
        solve_zones!(flow; end_time=3.0)
        density = pressure * mass ./ (8.31446261815324 .* flow.temperature[33, 2:17, 2:5])
        carried = density .* flow.u[34, 2:17, 2:5, 1]
        entering_heat = sum(flow.conductance[2, j, k, 1] * (300 - flow.temperature[2, j, k]) for j in 2:17, k in 2:5) / 160^2
        given = 2 * flux * 0.2 * 4 / 160
        @test sum(carried) / 160^2 ≈ inlet_density * 0.5 * 0.1 * 4 / 160 rtol = 0.01
        @test sum(carried .* (flow.temperature[33, 2:17, 2:5] .- 300)) * 1000 / 160^2 ≈ given + entering_heat rtol = 0.02
    end

    @testset "닫힌 액체 칸은 압력이 정해지고, 밀도가 일정하면 부력이 없다" begin
        liquid = ZoneMaterial("liquid"; density=1000.0, conductivity=0.6, specific_heat=4000.0, viscosity=1e-3)
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.125, (8, 4, 4))
        flow = ZoneFlow(grid, x -> x[1] < 0.5 ? 1 : 2, [liquid, zone_solid("block"; k=10.0)];
                          sides=[ZoneSide(1, :upper, :temperature; zone=2, value=350)], initial_temperature=300.0)
        for _ in 1:5
            step!(flow)
        end
        @test maximum(abs, flow.u) < 1e-12
        @test zone_mean_temperature(flow, 2) > 300
    end

    @testset "열이 빨리 퍼지는 고체: 긴 시간 간격과 짧은 간격의 답이 같다" begin
        # 멈춘 액체와 닿은 구리 같은 고체. 고체의 명시적 한계는 유체의 40배쯤 짧다. 한쪽 끝을 갑자기 데운다.
        function warmed_block(; step_scale=1.0, dt=nothing, end_time=2.0)
            liquid = ZoneMaterial("liquid"; density=1000.0, conductivity=0.6, specific_heat=4000.0, viscosity=2e-3)
            copper = zone_solid("block"; k=400.0, density=8900.0, c=385.0)
            grid = StaggeredGrid((0.0, 0.0, 0.0), 1e-3, (32, 4, 4))
            flow = ZoneFlow(grid, x -> x[1] < 8e-3 ? 1 : 2, [liquid, copper];
                              sides=[ZoneSide(1, :upper, :heat_flux; zone=2, value=1e5)], initial_temperature=300.0)
            while flow.time < end_time * (1 - 1e-12)
                step!(flow; dt=min(dt === nothing ? step_scale * stable_time_step(flow) : dt, end_time - flow.time))
            end
            return flow
        end
        exact = warmed_block(dt=5e-4)
        long = warmed_block()
        @test long.steps < exact.steps / 20
        rise = maximum(exact.temperature[2:33, 2:5, 2:5]) - 300
        difference(flow) = maximum(abs, flow.temperature[2:33, 2:5, 2:5] - exact.temperature[2:33, 2:5, 2:5]) / rise
        @test difference(long) < 1e-3
        # 준 열이 모두 쌓인다. 켤레 기울기법의 오차만 남는다.
        stored = 1000.0 * 4000 * 8e-3 * (zone_mean_temperature(long, 1) - 300) + 8900.0 * 385 * 24e-3 * (zone_mean_temperature(long, 2) - 300)
        @test stored ≈ 1e5 * 2.0 rtol = 1e-7
        # 같은 간격으로 나누면 오차가 간격의 제곱에 비례한다.
        coarse, fine = difference(warmed_block(dt=0.1)), difference(warmed_block(dt=0.05))
        @test 3 < coarse / fine < 5
    end

    @testset "잘못된 입력" begin
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.25, (4, 4, 4))
        gas = ZoneMaterial("gas"; gas_mass=0.0289, conductivity=0.03, specific_heat=1000.0, viscosity=2e-5)
        solid = zone_solid("solid"; k=1.0)
        @test_throws ArgumentError ZoneFlow(grid, x -> 1, [gas]; initial_temperature=300.0)
        @test_throws ArgumentError ZoneFlow(grid, x -> 1, [solid, gas]; initial_temperature=300.0)
        @test_throws ArgumentError ZoneFlow(grid, x -> 3, [solid]; initial_temperature=300.0)
        @test_throws ArgumentError ZoneFlow(grid, x -> 1, [solid]; sides=[ZoneSide(1, :lower, :inflow; value=1.0, temperature=300)], initial_temperature=300.0)
        @test_throws ArgumentError ZoneMaterial("both"; density=1.0, gas_mass=0.03, conductivity=1.0, specific_heat=1.0, viscosity=1.0)
        @test_throws ArgumentError ZoneSide(1, :lower, :inflow; value=1.0)
    end

    @testset "케이스 파일" begin
        box(lower, upper) = Dict{String, Any}("lower" => lower, "upper" => upper)
        params = Dict{String, Any}(
            "domain" => box([0.0, 0.0, 0.0], [0.4, 0.2, 0.1]),
            "zone" => [Dict{String, Any}("name" => "plate", "boxes" => [box([0.0, 0.0, 0.0], [0.4, 0.2, 0.1])], "density" => 100.0, "conductivity" => 10.0, "specific_heat" => 100.0),
                       Dict{String, Any}("name" => "air", "boxes" => [box([0.0, 0.1, 0.0], [0.4, 0.2, 0.1])], "molar_mass" => 0.0289, "viscosity" => 1e-3,
                                         "conductivity" => 1.0, "specific_heat" => 1000.0, "velocity" => [0.2, 0.0, 0.0])],
            "condition" => [Dict{String, Any}("zone" => "plate", "side" => "y_min", "type" => "temperature", "temperature" => 400.0),
                            Dict{String, Any}("zone" => "air", "side" => "x_min", "type" => "inflow", "speed" => 0.2, "temperature" => 300.0),
                            Dict{String, Any}("zone" => "air", "side" => "x_max", "type" => "outflow")],
            "contact" => [Dict{String, Any}("zones" => ["air", "plate"], "thickness" => 1e-3, "conductivity" => 0.1)],
            "temperature" => Dict{String, Any}("initial" => 300.0, "gravity" => [0.0, -9.81, 0.0]),
            "grid" => Dict{String, Any}("cell_size" => 0.025), "time" => Dict{String, Any}("end_time" => 0.5),
            "report" => Dict{String, Any}("probes" => [Dict{String, Any}("name" => "middle", "point" => [0.2, 0.15, 0.05])]),
            "output" => Dict{String, Any}("vtk" => "zones.vtk", "vtk_interval" => 0.25, "history" => "zones.csv"))
        folder = mktempdir()
        result = NuriFlow3D.run_flow3d(params; base_directory=folder)
        report = Dict(result.report)
        @test 300 < report["air_mean_K"] < report["plate_mean_K"] < 400
        @test report["plate_to_air_W"] > 0
        @test 300 < report["middle_temperature_K"] < 400 && report["middle_speed_m_s"] > 0
        @test isfile(joinpath(folder, "zones.vtk")) && isfile(joinpath(folder, "zones_0001.vtk"))
        rows = readlines(joinpath(folder, "zones.csv"))
        @test rows[1] == "time_s,plate_mean_K,air_mean_K"
        @test parse(Float64, split(rows[end], ",")[2]) ≈ report["plate_mean_K"]
        @test occursin("plate_mean_K", NuriFlow3D.flow3d_summary(result))

        changed(edit) = (copied = deepcopy(params); edit(copied); copied)
        for edit in (table -> table["zone"][2]["name"] = "plate", table -> table["condition"][1]["zone"] = "steel", table -> table["condition"][1]["type"] = "hot",
                     table -> table["contact"][1]["resistance"] = 1.0, table -> delete!(table["time"], "end_time"), table -> table["geometry"] = Dict{String, Any}(),
                     table -> delete!(table["condition"][2], "speed"), table -> delete!(table["temperature"], "initial"))
            @test_throws ArgumentError NuriFlow3D.run_flow3d(changed(edit))
        end
        coarse = NuriFlow3D.run_flow3d(changed(table -> (table["grid"]["cell_size"] = 0.04; delete!(table, "output"))))
        @test occursin("칸 면에 놓이지 않아", NuriFlow3D.flow3d_summary(coarse))
    end
end
