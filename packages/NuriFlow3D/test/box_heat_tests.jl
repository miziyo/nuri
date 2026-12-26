# 상자 유동의 온도와 부력: 전도의 정확해, 열유속과 조각, 단열인 몸, 자연 대류의 열 균형, 케이스 파일의 오류.
box_heat_case(; changes...) = merge(Dict{String, Any}(
    "fluid" => Dict{String, Any}("viscosity" => 1e-3, "density" => 2.0, "conductivity" => 0.4, "specific_heat" => 100.0),
    "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [1.0, 0.25, 1.0]),
    "boundary" => Dict{String, Any}("x_min" => Dict{String, Any}("type" => "wall", "temperature" => 310.0),
                                    "x_max" => Dict{String, Any}("type" => "wall", "temperature" => 300.0),
                                    "y_min" => "slip", "y_max" => "slip"),
    "grid" => Dict{String, Any}("cell_size" => 0.125),
), Dict{String, Any}(String(name) => value for (name, value) in changes))

# 흐름 없이 온도만 전진한다 (속도 0).
function conduct!(heat, grid, open_fraction, steps)
    u = vector_field(grid)
    dt = 0.15 * grid.h^2 / heat.diffusivity
    for n in 1:steps
        NuriFlow3D.heat_rate!(heat.rate, heat, u, open_fraction, grid, CentralScheme())
        @. heat.temperature += dt * heat.rate
        NuriFlow3D.apply_heat_sides!(heat, grid)
    end
    return heat
end

# 칸 크기 h로 읽은 값의 봉우리: 가장 큰 값과 양옆 값을 지나는 2차식의 꼭짓점. 그대로 읽은 최댓값은 봉우리가 칸 사이에 있을 때 작게 나온다.
function peak_value(values)
    middle = clamp(argmax(values), 2, length(values) - 1)
    before, top, after = values[middle - 1], values[middle], values[middle + 1]
    return top + (after - before)^2 / (8 * (2 * top - before - after))
end

@testset "상자 유동의 온도와 부력" begin
    insulated = SideHeat(:gradient, 0.0)
    grid = StaggeredGrid((0.0, 0.0, 0.0), 0.125, (8, 2, 8))

    @testset "전도: 온도와 열유속을 정한 벽 사이의 직선 분포" begin
        # 왼쪽에서 q/k = 8 K/m가 들어오고 오른쪽은 300 K다. T(x) = 300 + 8 (1 − x).
        heat = BoxHeat(grid; diffusivity=0.01, reference_temperature=300.0, initial_temperature=300.0,
                       lower=(SideHeat(:gradient, 8.0), insulated, insulated), upper=(SideHeat(:temperature, 300.0), insulated, insulated))
        conduct!(heat, grid, ones(array_size(grid)..., 3), 4000)
        for cell in interior_cells(grid)
            @test heat.temperature[cell] ≈ 300 + 8 * (1 - cell_center(grid, cell)[1]) atol = 1e-6
        end
    end

    @testset "단열인 몸: 데운 벽과 식힌 벽의 열이 같고 몸을 지나는 열은 없다" begin
        slab = shape_from_table(Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "box", "center" => [0.5, 0.125, 0.25], "size" => [0.25, 1.0, 0.5])]))
        fine = StaggeredGrid((0.0, 0.0, 0.0), 0.0625, (16, 4, 16))
        body = measure_body(fine, slab)
        heat = BoxHeat(fine; diffusivity=0.01, reference_temperature=0.5, initial_temperature=0.5,
                       lower=(SideHeat(:temperature, 1.0), insulated, insulated), upper=(SideHeat(:temperature, 0.0), insulated, insulated))
        conduct!(heat, fine, body.fluid_fraction, 8000)
        walls = VelocityBC((0.0, 0.0, 0.0))
        simulation = FlowSimulation(fine, DomainBoundaries((walls, walls, walls), (walls, walls, walls)); nu=0.01, heat=heat)
        entering, leaving = side_heat_flow(simulation, 1, :lower), -side_heat_flow(simulation, 1, :upper)
        @test entering ≈ leaving rtol = 1e-3
        # 몸이 없을 때의 열 α A ΔT / L = 0.01 · 0.25보다 작고, 막힌 높이 (절반)만큼 모두 막은 값보다 크다.
        @test 0.5 * 0.0025 < entering < 0.9 * 0.0025
    end

    @testset "자연 대류: Ra 1000의 정사각형 공동" begin
        # de Vahl Davis (1983): Nu 1.118, 가장 큰 속도 3.649 (수평), 3.697 (수직) (α/L). 칸 16개의 허용 차이 2 %.
        cells, prandtl, rayleigh = 16, 0.71, 1e3
        square = StaggeredGrid((0.0, 0.0, 0.0), 1 / cells, (cells, 2, cells))
        heat = BoxHeat(square; diffusivity=1.0, expansion=1.0, reference_temperature=0.0, gravity=(0.0, 0.0, -rayleigh * prandtl), initial_temperature=0.0,
                       lower=(SideHeat(:temperature, 0.5), insulated, insulated), upper=(SideHeat(:temperature, -0.5), insulated, insulated))
        wall = VelocityBC((0.0, 0.0, 0.0))
        simulation = FlowSimulation(square, DomainBoundaries((wall, SlipBC(), wall), (wall, SlipBC(), wall)); nu=prandtl,
                                    reference_velocity=buoyant_speed(heat, square), heat=heat)
        @test buoyant_speed(heat, square) ≈ sqrt(rayleigh * prandtl)
        status = run_until_steady!(simulation; end_time=1.0, steady_tolerance=1e-5)
        @test status.steady
        depth = 2 / cells
        @test side_heat_flow(simulation, 1, :lower) / depth ≈ 1.118 rtol = 0.01
        @test side_heat_flow(simulation, 1, :lower) ≈ -side_heat_flow(simulation, 1, :upper) rtol = 1e-3
        centers = [(k - 0.5) / cells for k in 1:cells]
        @test peak_value([abs(velocity_at(simulation, (0.5, 0.05, z))[1]) for z in centers]) ≈ 3.649 rtol = 0.015
        @test peak_value([abs(velocity_at(simulation, (x, 0.05, 0.5))[3]) for x in centers]) ≈ 3.697 rtol = 0.015
    end

    @testset "케이스 파일" begin
        # 데운 벽 쪽 유체가 위로 간다. 중력의 기본값은 −z다.
        fluid = merge(box_heat_case()["fluid"], Dict{String, Any}("expansion" => 1e-3))
        time_table = Dict{String, Any}("mode" => "transient", "end_time" => 2.0)
        probes = Dict{String, Any}("probes" => Any[Dict{String, Any}("name" => "left", "point" => [0.07, 0.125, 0.5])])
        result = run_flow3d(box_heat_case(fluid=fluid, time=time_table, report=probes))
        report = Dict(result.report)
        @test report["left_uz"] > 0
        @test 305 < report["left_temperature_K"] < 310
        @test report["x_min_heat_W"] > 0 > report["x_max_heat_W"]
        @test 300 < report["temperature_min_K"] < report["temperature_max_K"] < 310
        decisions = Dict(decision.name => decision for decision in result.decisions.decisions)
        @test decisions["temperature.initial"].value == 305
        @test decisions["temperature.disturbance"].value ≈ 0.01

        # 바닥의 조각만 데운다. 조각의 열은 그 면 전체의 열과 같다.
        patch = Dict{String, Any}("name" => "heater", "side" => "z_min", "lower" => [0.25, 0.0, 0.0], "upper" => [0.75, 0.25, 0.0], "heat_flux" => 20.0)
        patched = Dict(run_flow3d(box_heat_case(fluid=fluid, time=time_table, heat=Any[patch])).report)
        @test patched["heater_heat_W"] ≈ 20 * 0.5 * 0.25
        @test patched["z_min_heat_W"] ≈ patched["heater_heat_W"]

        vtk_path = joinpath(mktempdir(), "heat.vtk")
        run_flow3d(box_heat_case(fluid=fluid, time=time_table, output=Dict{String, Any}("vtk" => vtk_path)))
        @test occursin("SCALARS temperature", read(vtk_path, String))

        missing_heat = Dict{String, Any}("viscosity" => 1e-3, "density" => 1.0, "conductivity" => 0.4)
        inflow = Dict{String, Any}("x_min" => Dict{String, Any}("type" => "inflow", "velocity" => [1.0, 0.0, 0.0]), "x_max" => "outflow")
        both = Dict{String, Any}("x_min" => Dict{String, Any}("type" => "wall", "temperature" => 1.0, "heat_flux" => 1.0))
        tiny = merge(patch, Dict{String, Any}("lower" => [0.3, 0.1, 0.0], "upper" => [0.301, 0.101, 0.0]))
        for bad in (box_heat_case(fluid=missing_heat), box_heat_case(boundary=inflow), box_heat_case(fluid=fluid, boundary=both),
                    box_heat_case(fluid=fluid, heat=Any[tiny]), box_heat_case(fluid=fluid, heat=Any[merge(patch, Dict{String, Any}("side" => "top"))]),
                    box_heat_case(fluid=fluid, temperature=Dict{String, Any}("start" => 1.0)),
                    box_heat_case(fluid=fluid, grid=Dict{String, Any}("type" => "octree")), box_heat_case())
            @test_throws ArgumentError run_flow3d(bad)
        end
    end
end
