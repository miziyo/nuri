# 상자 안의 물체 주위 흐름을 표면으로 칸을 잘라 푸는 방법 (`BodyInBox`)
using Test
using NuriFlow3D
using NuriGeometry

function sphere_box_case(; grid=Dict{String, Any}(), time=Dict{String, Any}(), report=Dict{String, Any}())
    return Dict{String, Any}(
        "fluid" => Dict{String, Any}("viscosity" => 0.05),
        "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [2.0, 1.0, 1.0]),
        "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "sphere", "center" => [0.6, 0.5, 0.5], "radius" => 0.2)]),
        "boundary" => Dict{String, Any}("x_min" => Dict{String, Any}("type" => "inflow", "velocity" => [1.0, 0.0, 0.0]),
            "x_max" => "outflow", "y_min" => "slip", "y_max" => "slip", "z_min" => "slip", "z_max" => "slip"),
        "grid" => merge(Dict{String, Any}("cell_size" => 0.05), grid),
        "time" => merge(Dict{String, Any}("end_time" => 6.0, "steady_tolerance" => 1e-3), time),
        "report" => merge(Dict{String, Any}("reference_velocity" => 1.0, "reference_area" => pi * 0.2^2), report),
    )
end

box_boundaries(inflow) = DomainBoundaries((inflow, SlipBC(), SlipBC()), (OutflowBC(), SlipBC(), SlipBC()))
settings_of(result) = Dict(decision.name => decision for decision in result.decisions)

@testset "상자에서 물체를 뺀 형상과 포트" begin
    sphere = Sphere((0.6, 0.5, 0.5), 0.2)
    lower, upper = (0.0, 0.0, 0.0), (2.0, 1.0, 1.0)
    domain = BodyInBox(lower, upper, sphere)
    @test signed_distance(domain, (1.9, 0.5, 0.5)) ≈ -0.1
    @test signed_distance(domain, (0.6, 0.5, 0.75)) ≈ -0.05
    @test signed_distance(domain, (0.6, 0.5, 0.5)) ≈ 0.2
    @test signed_distance(domain, (2.3, 1.4, 0.5)) ≈ 0.5

    region = cut_body_region(sphere, box_boundaries(VelocityBC((1.5, 0.0, 0.0))), lower, upper)
    inflow, outflow = region.ports
    @test (inflow.name, inflow.velocity, inflow.axis, inflow.side) == ("inflow", 1.5, 1, -1)
    @test (outflow.name, outflow.pressure, outflow.axis, outflow.side) == ("outflow", 0.0, 1, 1)
    @test length(region.symmetry) == 4

    # 유입 면이 격자의 끝과 겹친다. 떨어져 있으면 유입 속도가 실제보다 앞에서 정해진다.
    grid = NuriFlow3D.cut_body_grid(region, 0.05)
    @test grid.origin == lower
    @test grid.dims == (40, 20, 20)
end

@testset "표면으로 칸을 자를 수 있는지" begin
    sphere = Sphere((0.6, 0.5, 0.5), 0.2)
    lower, upper = (0.0, 0.0, 0.0), (2.0, 1.0, 1.0)
    obstacle(shape, boundaries) = NuriFlow3D.cut_body_obstacle(shape, boundaries, lower, upper)
    @test obstacle(sphere, box_boundaries(VelocityBC((1.0, 0.0, 0.0)))) === nothing
    @test occursin("유입과 유출", obstacle(sphere, box_boundaries(VelocityBC((1.0, 0.2, 0.0)))))
    @test occursin("유입이나 유출 면에 닿는다", obstacle(Sphere((0.1, 0.5, 0.5), 0.2), box_boundaries(VelocityBC((1.0, 0.0, 0.0)))))
    @test occursin("같은 자리", obstacle(Sphere((0.6, 0.2, 0.5), 0.2), box_boundaries(VelocityBC((1.0, 0.0, 0.0)))))

    chosen = settings_of(run_flow3d(sphere_box_case(; time=Dict{String, Any}("end_time" => 0.05))))
    @test (chosen["grid.body_surface"].value, chosen["grid.body_surface"].mode) == ("cut", :auto)
    surface = settings_of(run_flow3d(sphere_box_case(; time=Dict{String, Any}("end_time" => 0.05), report=Dict{String, Any}("force_method" => "surface"))))
    @test surface["grid.body_surface"].value == "smooth"
    @test occursin("표면 적분", surface["grid.body_surface"].reason)
    @test_throws ArgumentError run_flow3d(sphere_box_case(; grid=Dict{String, Any}("body_surface" => "sharp")))
    @test_throws ArgumentError run_flow3d(sphere_box_case(; grid=Dict{String, Any}("body_surface" => "cut"), report=Dict{String, Any}("force_method" => "surface")))
end

@testset "구가 받는 힘: 상자의 크기와 격자의 종류에 매이지 않는다" begin
    result = run_flow3d(sphere_box_case())
    simulation, sphere = result.simulation, Sphere((0.6, 0.5, 0.5), 0.2)
    @test result.run_status.steady
    @test flows_around_body(simulation)
    drag_n = body_force(simulation, BodyForceBox(simulation, sphere, 2))[1]
    @test drag_n > 0
    for margin_cells in (3, 4, 5)
        force_n = body_force(simulation, BodyForceBox(simulation, sphere, margin_cells))
        @test force_n[1] ≈ drag_n rtol=0.01
        @test abs(force_n[2]) + abs(force_n[3]) < 1e-3 * drag_n
    end
    octree = run_flow3d(sphere_box_case(; grid=Dict{String, Any}("type" => "octree", "levels" => 1)))
    reports = map(run -> Dict(run.report), (result, octree))
    @test reports[2]["force_coefficient_x"] ≈ reports[1]["force_coefficient_x"] rtol=0.03
    @test reports[2]["cells"] < 16000
    # 옥트리에서는 몸 둘레의 가장 가는 칸 안에서 재야 상자의 크기에 매이지 않는다.
    @test NuriFlow3D.force_box_margin(Dict{String, Any}(), octree.simulation) == 2
    @test body_force(octree.simulation, BodyForceBox(octree.simulation, sphere, 1))[1] ≈ body_force(octree.simulation, BodyForceBox(octree.simulation, sphere, 2))[1] rtol=0.01
end

@testset "두께가 뿌리 칸 하나인 옥트리에서도 힘을 잰다" begin
    params = sphere_box_case(; grid=Dict{String, Any}("type" => "octree", "levels" => 2), time=Dict{String, Any}("end_time" => 0.1))
    params["domain"]["upper"] = [2.0, 1.0, 0.2]
    params["geometry"]["shapes"] = Any[Dict{String, Any}("type" => "cylinder", "center" => [0.6, 0.5, 0.1], "axis" => [0.0, 0.0, 1.0], "radius" => 0.2, "length" => 1.0)]
    result = run_flow3d(params)
    @test Dict(result.report)["force_coefficient_x"] > 0
    @test velocity_at(result.simulation, (1.0, 0.5, 0.2))[3] ≈ 0 atol=1e-9
    # 힘을 재는 상자를 만든 뒤에 전진해도 된다.
    params["time"]["mode"] = "transient"
    @test Dict(run_flow3d(params).report)["force_coefficient_x_mean"] > 0
end

@testset "비정상으로 푼 힘은 정상 해의 힘에 닿는다" begin
    steady = Dict(run_flow3d(sphere_box_case()).report)
    for type in ("uniform", "octree")
        grid = type == "octree" ? Dict{String, Any}("type" => type, "levels" => 1) : Dict{String, Any}("type" => type)
        result = run_flow3d(sphere_box_case(; grid=grid, time=Dict{String, Any}("mode" => "transient", "end_time" => 6.0, "statistics_start" => 5.5)))
        report = Dict(result.report)
        @test report["force_coefficient_x_mean"] ≈ steady["force_coefficient_x"] rtol=0.03
    end
end
