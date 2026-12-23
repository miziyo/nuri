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
            @test prod(volume.counts) <= 60_000 && size(volume.speed_m_s) == volume.counts
            place(index) = volume.lower_m .+ (Tuple(index) .- 1) .* volume.spacing_m
            radius_of(index) = hypot(place(index)[2] - (box.lo[2] + box.hi[2]) / 2, place(index)[3] - (box.lo[3] + box.hi[3]) / 2)
            is_middle(index) = 0.3 < (place(index)[1] - x_low) / (x_high - x_low) < 0.7
            inside = [index for index in CartesianIndices(volume.speed_m_s) if is_middle(index) && volume.wall_distance_m[index] < 0]
            @test length(inside) > 200
            @test all(inside) do index
                parabola = 2 * mean_speed * (1 - (2 * radius_of(index) / diameter)^2)
                isapprox(volume.speed_m_s[index], parabola; atol=0.08 * mean_speed)
            end
            # 벽을 사이에 둔 두 점을 직선으로 이으면 벽에서 속력이 거의 0이다.
            at_wall = Float64[]
            for index in inside, axis in 2:3
                outer = index + CartesianIndex(ntuple(==(axis), 3))
                inner_m, outer_m = -volume.wall_distance_m[index], volume.wall_distance_m[outer]
                if outer_m > 0
                    push!(at_wall, (volume.speed_m_s[index] * outer_m + volume.speed_m_s[outer] * inner_m) / (inner_m + outer_m))
                end
            end
            @test length(at_wall) > 50 && maximum(abs, at_wall) < 0.15 * mean_speed

            change = coarser_flow_change(result)
            @test change.flow_rate < 1e-6 # 유량은 유입이 정한다.
            @test 0 < change.pressure < 0.1
        end
    end
end
