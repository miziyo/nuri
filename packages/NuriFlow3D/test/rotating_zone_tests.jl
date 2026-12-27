# 도는 영역 (MRF): 통째로 도는 통에서는 유체도 강체처럼 돈다. 벽이 유체를 밀고, 원심력을 압력이 버틴다.

@testset "벽 마찰량의 면 평균과 아래쪽 경계" begin
    for direction in 1:3
        field = zeros(4, 4, 4)
        inside = CartesianIndex(2, 2, 2)
        edge = inside - NuriFlow3D.unit_offset(direction)
        @test NuriFlow3D.wall_face_mean(field, edge, direction) == 0.0
        field[edge] = 2.0
        @test NuriFlow3D.wall_face_mean(field, edge, direction) == 2.0
        @test NuriFlow3D.wall_face_mean(field, inside, direction) == 2.0
        field[inside] = 6.0
        @test NuriFlow3D.wall_face_mean(field, inside, direction) == 4.0
        field[edge] = 0.0
        @test NuriFlow3D.wall_face_mean(field, inside, direction) == 6.0
    end
end

@testset "도는 영역" begin
    side = 0.1
    spin = 20.0
    middle = (side / 2 * (cos(0.3) - sin(0.3)), side / 2 * (cos(0.3) + sin(0.3)), side / 2)
    cube = boundary_faces(read_stl(write_cube_stl(tempname() * ".stl", side; turn=0.3)))
    zone(; options...) = RotatingZone(; center=middle, angular_velocity=(0.0, 0.0, spin), radius=side, options...)
    top_and_bottom = [1, 2]

    @testset "영역 안의 벽" begin
        @test NuriFlow3D.is_in_zone(zone(; length=0.02), middle)
        @test !NuriFlow3D.is_in_zone(zone(; length=0.02), middle .+ (0.0, 0.0, 0.011))
        moving = zone_wall(cube, zone(), top_and_bottom)
        @test moving.region.numbers == [3, 4, 5, 6]
        @test zone_wall(cube, RotatingZone(; center=middle, angular_velocity=(0.0, 0.0, spin), radius=0.3 * side), top_and_bottom) === nothing
        # 벽 하나가 영역 안팎에 걸치면 안 된다.
        @test_throws ArgumentError zone_wall(cube, RotatingZone(; center=middle .+ (0.05, 0.0, 0.0), angular_velocity=(0.0, 0.0, spin), radius=0.8 * side), top_and_bottom)
        @test_throws ArgumentError RotatingZone(; center=middle, angular_velocity=(0.0, 0.0, 0.0), radius=side)
        @test_throws ArgumentError RotatingZone(; center=middle, angular_velocity=(0.0, 0.0, spin), radius=0.0)
    end

    @testset "케이스 파일" begin
        table(pairs...) = Dict{String, Any}(pairs...)
        case = table("fluid" => table("viscosity" => 1e-6), "geometry" => table("stl" => write_cube_stl(tempname() * ".stl", side; turn=0.3)),
                     "symmetry" => table("faces" => top_and_bottom), "grid" => table("cell_size" => side / 10), "time" => table("end_time" => 0.02),
                     "rotating_zone" => table("center" => collect(middle), "angular_velocity" => [0.0, 0.0, spin], "radius" => side),
                     "report" => table("forces" => [table("name" => "wall", "center" => collect(middle))]))
        result = run_flow3d(case)
        @test result.simulation.turbulence.is_standard
        @test result.simulation.rotating_frame.zone.radius == side
        # 네모난 통의 벽이 유체를 민다. 멈춘 유체에서 시작해도 벽 옆의 유체는 곧 움직인다.
        @test maximum(cell -> abs(result.simulation.u[cell, 1]), result.simulation.cuts.faces[1]) > 0.3 * spin * side / 2
        @test isfinite(Dict(result.report)["wall_moment_z_N_m"])
        for (name, value) in ("turbulence" => table("model" => "none"), "grid" => table("type" => "octree"),
                              "rotating_zone" => table("center" => collect(middle), "radius" => side), "wall" => [table("faces" => [3], "velocity" => [0.0, 0.0, 1.0])],
                              "rotating_zone" => merge(case["rotating_zone"], table("speed" => 1.0)))
            @test_throws ArgumentError run_flow3d(merge(case, table(name => value)))
        end
    end

    region = FluidRegion(cube, FlowPort[], [zone_wall(cube, zone(), top_and_bottom)], top_and_bottom)
    settings = (nu=1e-6, reference_velocity=spin * side / 2, reference_length=side)
    @test_throws ArgumentError InternalFlowSimulation(region, side / 12; rotating_zone=zone(), settings...)

    @testset "강체 회전이 그대로 남음: $(is_standard ? "표준" : "Realizable") k-ε" for is_standard in (false, true)
        simulation = InternalFlowSimulation(region, side / 12; turbulence=true, standard_turbulence=is_standard, rotating_zone=zone(), settings...)
        frame = simulation.rotating_frame
        simulation.u .= frame.frame_velocity
        NuriFlow3D.fill_port_ghosts!(simulation, simulation.u)
        for _ in 1:200
            step!(simulation)
        end
        errors = [abs(simulation.u[cell, d] - frame.frame_velocity[cell, d]) for d in 1:3 for cell in simulation.cuts.faces[d]]
        # 벽 법칙은 벽에서 1.5칸 떨어진 점의 속도를 벽의 속도와 견주므로, 강체 회전에서도 벽 옆에 작은 마찰이 남는다.
        @test sum(errors) / length(errors) < 0.005 * spin * side / 2
        @test maximum(errors) < 0.08 * spin * side / 2
        @test NuriFlow3D.max_divergence(simulation) < 1e-3 * spin
        # 압력 차이는 Ω² r²/2
        radius = 0.35 * side
        rise = pressure_at(simulation, middle .+ (radius, 0.0, 0.0)) - pressure_at(simulation, middle)
        @test rise ≈ spin^2 * radius^2 / 2 rtol = 0.03
    end
end
