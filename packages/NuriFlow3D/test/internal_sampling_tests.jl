# 내부 유동의 표본 (화면의 단면)과, 칸을 키워 다시 푼 답과의 차이. 기준은 곧은 관의 Poiseuille 해다.

@testset "내부 유동의 표본과 칸 크기의 오차" begin
    nu, density, diameter, mean_speed = 1e-6, 1000.0, 0.01, 5e-4
    gradient = 32 * nu * density * mean_speed / diameter^2 # 압력 기울기 (Pa/m)
    table(pairs...) = Dict{String, Any}(pairs...)
    pipe_case(grid) = table("fluid" => table("viscosity" => nu, "density" => density), "geometry" => table("step" => PIPE_STEP),
        "port" => Any[table("name" => "in", "faces" => [3], "type" => "inflow", "velocity" => mean_speed), table("name" => "out", "faces" => [2], "type" => "pressure", "pressure" => 1.0)],
        "grid" => grid)
    for (kind, grid) in ("균일 격자" => table("cell_size" => diameter / 11), "옥트리" => table("type" => "octree", "cell_size" => diameter / 11, "cells_across" => 11.0))
        @testset "$(kind)" begin
            result = run_flow3d(pipe_case(grid))
            simulation = result.simulation
            @test result.run_status.steady
            drop = Dict(result.report)["pressure_drop_in_to_out_Pa"]
            box = NuriGeometry.bounding_box(simulation.region.shape)
            x_low, x_high = box.lo[1], box.hi[1]
            # 압력은 벽 바로 옆에서도 흐름 방향으로만 바뀐다. pressure_at은 벽 속의 0을 섞어 읽는다.
            for x in (0.3 * x_low + 0.7 * x_high, 0.6 * x_low + 0.4 * x_high), radius in (0.0, 0.3 * diameter, 0.499 * diameter)
                middle = (box.lo[2] + box.hi[2]) / 2
                expected = 1.0 + gradient * (x_high - x) # 나가는 곳 (x가 큰 끝)의 압력은 1 Pa이다.
                @test fluid_pressure(simulation, (x, middle + radius, (box.lo[3] + box.hi[3]) / 2)) ≈ expected atol = 0.05 * drop
            end
            speed, point = fastest_point(simulation)
            @test speed ≈ 2 * mean_speed rtol = 0.03

            volume = fluid_volume(simulation; largest_count=60_000)
            @test prod(volume.counts) <= 60_000 && size(volume.speed_m_s) == (volume.counts..., 1) # 정상 흐름은 시각이 하나다.
            speeds = volume.speed_m_s[:, :, :, 1]
            place(index) = volume.lower_m .+ (Tuple(index) .- 1) .* volume.spacing_m
            radius_of(index) = hypot(place(index)[2] - (box.lo[2] + box.hi[2]) / 2, place(index)[3] - (box.lo[3] + box.hi[3]) / 2)
            is_middle(index) = 0.3 < (place(index)[1] - x_low) / (x_high - x_low) < 0.7
            inside = [index for index in CartesianIndices(speeds) if is_middle(index) && volume.wall_distance_m[index] < 0]
            @test length(inside) > 200
            @test all(inside) do index
                parabola = 2 * mean_speed * (1 - (2 * radius_of(index) / diameter)^2)
                isapprox(speeds[index], parabola; atol=0.08 * mean_speed)
            end
            # 벽을 사이에 둔 두 점을 직선으로 이으면 벽에서 속력이 거의 0이다.
            at_wall = Float64[]
            for index in inside, axis in 2:3
                outer = index + CartesianIndex(ntuple(==(axis), 3))
                inner_m, outer_m = -volume.wall_distance_m[index], volume.wall_distance_m[outer]
                if outer_m > 0
                    push!(at_wall, (speeds[index] * outer_m + speeds[outer] * inner_m) / (inner_m + outer_m))
                end
            end
            @test length(at_wall) > 50 && maximum(abs, at_wall) < 0.15 * mean_speed

            @test largest_reynolds(result) ≈ mean_speed * diameter / nu rtol = 0.05
            change = coarser_flow_change(result)
            @test change.flow_rate < 1e-6 # 유량은 유입이 정한다.
            @test 0 < change.pressure < 0.1
        end
    end
end

# 정사각형 통로 (x 방향으로 24 mm)의 STL. 한 변이 `sides_m[1]`에서 `sides_m[2]`로 바뀐다.
function write_tapered_channel(path, sides_m)
    corners = [(x, y * side / 2, z * side / 2) for (x, side) in zip((0.0, 0.024), sides_m) for (y, z) in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    around = [(a, mod1(a + 1, 4), mod1(a + 1, 4) + 4, a + 4) for a in 1:4]
    open(path, "w") do io
        println(io, "solid channel")
        for (a, b, c, d) in [(4, 3, 2, 1); (5, 6, 7, 8); around], triangle in ((a, b, c), (a, c, d))
            println(io, "facet normal 0 0 0\nouter loop")
            foreach(corner -> println(io, "vertex ", join(corners[corner], ' ')), triangle)
            println(io, "endloop\nendfacet")
        end
        println(io, "endsolid channel")
    end
end

@testset "좁아지는 통로의 레이놀즈 수와 칸을 키우지 못하는 격자" begin
    mktempdir() do folder
        path = joinpath(folder, "channel.stl")
        write_tapered_channel(path, (0.008, 0.004))
        faces = NuriGeometry.boundary_faces(NuriGeometry.shape_from_table(Dict{String, Any}("stl" => path)))
        number_at(x) = only(face.number for face in faces.faces if face.kind == "plane" && isapprox(face.center[1], x; atol=1e-6))
        table(pairs...) = Dict{String, Any}(pairs...)
        params = table("fluid" => table("viscosity" => 1e-6, "density" => 1000.0), "geometry" => table("stl" => path), "grid" => table("cell_size" => 0.0005),
            "port" => Any[table("name" => "in", "faces" => [number_at(0.0)], "type" => "inflow", "velocity" => 1e-3), table("name" => "out", "faces" => [number_at(0.024)], "type" => "pressure", "pressure" => 0.0)])
        result = run_flow3d(params)
        # 들어오는 곳은 8이고, 변이 절반인 나가는 곳은 16이다. 유입 속도와 가장 작은 지름으로 구하면 4가 된다.
        @test largest_reynolds(result) ≈ 16 rtol = 0.08
        # 칸이 통로만큼 크면 포트에 놓이는 칸이 너무 적어 풀 수 없다. 오류로 끝나지 않고 모른다고 답한다.
        @test coarser_flow_change(result; ratio=16) === nothing
    end
end
