# 직교·경사벽을 가진 정육면체의 실제 열용량과 초기 에너지 상승률
@testset "기하 부피와 열용량" begin
    flow = NuriFlow3D
    settings = (nu=1e-5, density=1.2, reference_velocity=1.0, reference_length=1.0)
    # |x| + |y| ≤ 반대각선인 마름모와 한 사분면 안 정사각형의 겹침 넓이
    square(t) = max(0.0, t)^2 / 2
    function fraction(point, h)
        reach = sqrt(0.5)
        depth = reach - abs(point[1]) - abs(point[2] - reach) + h
        return (square(depth) - 2 * square(depth - h) + square(depth - 2 * h)) / h^2
    end
    mktempdir() do dir
        for angle in (0.0, pi/4), count in (8, 16, 32)
            h = 1.0 / count
            path = write_cube_stl(joinpath(dir, "cube.stl"), 1.0; turn=angle)
            catalog = boundary_faces(read_stl(path))
            axis = (cos(angle), sin(angle), 0.0)
            side(sign) = findfirst(face -> sign * sum(face.direction .* axis) > 0.99, catalog.faces)
            ports = [FlowPort("in", catalog, [side(-1)]; velocity=1.0), FlowPort("out", catalog, [side(1)]; pressure=0.0)]
            for openings in (FlowPort[], ports)
                region = FluidRegion(catalog, openings)
                sim = InternalFlowSimulation(region, h; settings...)
                volumes = heat_cell_volumes(sim)
                centers = flow.heat_cells(sim)[2]
                expected = angle == 0 ? [0 < p[1] < 1 ? 1.0 : 0.0 for p in centers] : [fraction(p, h) for p in centers]
                @test sum(volumes) ≈ 1.0
                @test maximum(abs, volumes ./ h^3 .- expected) < 1e-10
                if isempty(openings)
                    wall = HeatBoundary("wall", region.wall_region.numbers, WallHeatFlux(10.0))
                    flow.add_buoyant_heat!(sim, [wall]; conductivity=0.026, specific_heat=1000.0,
                        expansion=0.0, reference_temperature=300.0, initial_temperature=300.0)
                    heat = sim.heat
                    exact = zeros(length(volumes))
                    for (cell, owner) in enumerate(heat.mesh.owners)
                        exact[owner] += expected[cell] * h^3
                    end
                    @test maximum(abs, heat.volumes .- exact) < 1e-10 * h^3
                    @test sum(patch.area_m2 for patch in heat.mesh.patches) ≈ 6.0
                    if angle == 0
                        # 두 벽이 만나는 칸에서 2h² 중 1.75h²만 세던 오류를 따로 검사한다.
                        areas = zeros(length(volumes))
                        for patch in heat.mesh.patches
                            areas[patch.cell] += patch.area_m2
                        end
                        target = [Base.count(x -> x == h/2 || x == 1 - h/2, point) for point in centers]
                        @test maximum(abs, areas ./ h^2 .- target) < 1e-10
                        dt = 1e-7
                        flow.advance_heat!(sim, heat, dt)
                        @test heat.heat_capacity * h^3 * sum(heat.temperature) / dt ≈ 60.0 rtol=1e-6
                    end
                    for absorption in (0.5, 1.0)
                        add_radiation!(sim; absorption, reradiates=false)
                        @test maximum(abs, heat.radiation.volumes .- exact) < 1e-10 * h^3
                    end
                else
                    # 연장부가 있는 부력 풀이에서도 복사원과 열용량은 같은 부피를 쓴다.
                    wall = HeatBoundary("wall", region.wall_region.numbers, WallHeatFlux(0.0))
                    flow.add_buoyant_heat!(sim, [wall]; conductivity=0.026, specific_heat=1000.0,
                        expansion=0.0, reference_temperature=300.0, initial_temperature=300.0,
                        port_temperatures=[300.0, 300.0])
                    add_radiation!(sim; absorption=0.5, reradiates=false)
                    @test maximum(abs, sim.heat.volumes .- sim.heat.radiation.volumes) == 0.0
                    @test all(>=(0), sim.heat.volumes)
                end
            end
        end
        # 축 순환으로 z 방향에도 경사진 벽을 만든다. 작은 유체 조각도 합에 포함해야 한다.
        for count in (8, 16, 32)
            path = write_cube_stl(joinpath(dir, "tilted.stl"), 1.0; turn=0.37)
            surface = read_stl(path)
            tilted = NuriGeometry.TriangleMesh([(z, x, y) for (x, y, z) in surface.vertices], surface.triangles)
            region = FluidRegion(boundary_faces(tilted), FlowPort[])
            sim = InternalFlowSimulation(region, 1.0 / count; settings...)
            @test sum(heat_cell_volumes(sim)) ≈ 1.0
            wall = HeatBoundary("wall", region.wall_region.numbers, WallHeatFlux(10.0))
            flow.add_buoyant_heat!(sim, [wall]; conductivity=0.026, specific_heat=1000.0,
                expansion=0.0, reference_temperature=300.0, initial_temperature=300.0)
            @test sum(sim.heat.volumes) ≈ 1.0
        end
    end
end
