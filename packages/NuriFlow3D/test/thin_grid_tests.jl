# 두께 방향으로 칸이 하나인 2D 격자: 칸 두 개와 같은 답, 얇은 방향이 어느 축이든 같은 답, 벽이 있으면 오류.
using Test
using NuriFlow3D

# 뚜껑이 움직이는 네모 (변 1 m, 뚜껑 1 m/s). `thin`은 얇은 축, `lid`는 뚜껑이 있는 축이고, 뚜껑은 남은 축 방향으로 움직인다.
function thin_cavity(layers, thin, lid; cells=16, steps=20)
    along = 6 - thin - lid
    h = 1 / cells
    grid = StaggeredGrid((0.0, 0.0, 0.0), h, ntuple(axis -> axis == thin ? layers : cells, 3))
    wall = VelocityBC((0.0, 0.0, 0.0))
    moving = VelocityBC(ntuple(axis -> axis == along ? 1.0 : 0.0, 3))
    lower = ntuple(axis -> axis == thin ? SlipBC() : wall, 3)
    upper = ntuple(axis -> axis == thin ? SlipBC() : axis == lid ? moving : wall, 3)
    simulation = FlowSimulation(grid, DomainBoundaries(lower, upper); nu=0.05, poisson_tolerance=1e-12)
    for _ in 1:steps
        step!(simulation)
    end
    layer = selectdim(simulation.u, thin, 2)
    plane = lid > along ? layer : permutedims(layer, (2, 1, 3))
    return plane[2:cells+1, 2:cells+1, [along, lid]]
end

@testset "두께 방향의 칸이 하나인 2D 격자" begin
    reference = thin_cavity(2, 3, 2)
    @test maximum(abs, reference) > 0.3
    @testset "칸 두 개와 같은 답" begin
        @test thin_cavity(1, 3, 2) ≈ reference rtol = 1e-9
    end
    @testset "얇은 방향이 x, y, z 어느 축이든 같은 답" begin
        for (thin, lid) in ((1, 3), (1, 2), (2, 3), (3, 1))
            @test thin_cavity(1, thin, lid) ≈ reference rtol = 1e-9
        end
    end
    @testset "칸이 하나인 방향에 벽이 있으면 오류" begin
        wall = VelocityBC((0.0, 0.0, 0.0))
        grid = StaggeredGrid((0.0, 0.0, 0.0), 0.25, (4, 4, 1))
        boundaries = DomainBoundaries((wall, wall, SlipBC()), (wall, wall, wall))
        @test_throws ArgumentError FlowSimulation(grid, boundaries; nu=0.01)
    end
    @testset "케이스의 칸 수" begin
        flow_case(z_entry) = Dict{String, Any}(
            "fluid" => Dict{String, Any}("viscosity" => 0.01),
            "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [1.0, 1.0, 0.125]),
            "boundary" => Dict{String, Any}("y_max" => Dict{String, Any}("type" => "wall", "velocity" => [1.0, 0.0, 0.0]),
                "z_min" => z_entry, "z_max" => z_entry),
            "grid" => Dict{String, Any}("cell_size" => 0.125),
            "time" => Dict{String, Any}("end_time" => 0.05))
        dims(z_entry) = NuriFlow3D.run_flow3d(flow_case(z_entry)).simulation.grid.dims
        @test dims("slip") == (8, 8, 1)
        @test dims(Dict{String, Any}("type" => "slip")) == (8, 8, 1)
        # 벽이 있는 방향은 칸 하나로 풀 수 없으므로 전처럼 8의 배수로 나눈다.
        @test dims("wall")[3] == 8
    end
end
