# 표면의 점에서 열을 주고받는 판: 한쪽은 온도 경계, 다른 쪽은 점마다 들어오는 열. 1차원 해석해와 비교한다.
@testset "표면의 점에서 열 주고받기" begin
    # 조각마다 2×2 가우스 점을 쓴다.
    # 두께 0.1 m, 넓이 1×1 m인 판. x = 0.05에서 300 K, x = −0.05에서 점마다 열을 준다.
    k, thickness = 10.0, 0.1
    slab = Box((0.0, 0.0, 0.0), (thickness, 1.0, 1.0))
    hot_side = RegionSelector(Box((thickness / 2, 0.0, 0.0), (1e-9, 1.2, 1.2)))
    problem = HeatProblem3D(slab; conductivity_W_mK=k, boundary_conditions=[TemperatureBC(hot_side, 300.0)])
    space = Q1Space(problem, uniform_heat_octree(slab, 0; root_size_m=0.031))
    side = 40
    reach = 1 / side / sqrt(12)
    pieces = [[(-thickness / 2, (i - 0.5) / side - 0.5 + a * reach, (j - 0.5) / side - 0.5 + b * reach) for a in (-1, 1) for b in (-1, 1)]
              for i in 1:side for j in 1:side]
    areas = fill(1 / side^2, side^2)
    exchange = SurfaceExchange(problem, space, pieces, areas, 50.0)

    # h A (T_준 − T_점)이 0이 되는 답: q = 2000 W/m²이면 표면은 300 + q t/k = 320 K다. 조각과 요소의 크기가 비슷해 자리마다 조금 다르다.
    solution = solve_exchange(exchange, 2000.0 .* areas, fill(320.0, side^2))
    @test all(value -> isapprox(value, 320.0; atol=0.2), exchange_temperatures(exchange, solution))
    heat, source = boundary_heat(solution)
    @test source == 0
    @test heat[1] ≈ -2000.0 rtol = 1e-3

    # Q = 0이고 T_준이 400 K이면 대류 경계와 같다: q = (400 − 300)/(1/h + t/k)
    convection = solve_exchange(exchange, zeros(side^2), fill(400.0, side^2))
    flux = 100 / (1 / 50.0 + thickness / k)
    @test boundary_heat(convection)[1][1] ≈ -flux rtol = 1e-3
    into_slab = sum(50.0 .* areas .* (400.0 .- exchange_temperatures(exchange, convection)))
    @test boundary_heat(convection)[1][1] + into_slab ≈ 0 atol = 1e-6 * flux

    @test_throws ArgumentError SurfaceExchange(problem, space, pieces, areas[1:3], 50.0)
    @test_throws ArgumentError SurfaceExchange(problem, space, pieces, areas, 0.0)
    @test_throws ArgumentError SurfaceExchange(problem, space, [[(1.0, 0.0, 0.0)]], [1.0], 50.0)

    path = write_heat_vtk(joinpath(mktempdir(), "slab.vtk"), space, solution.temperature_K)
    lines = readlines(path)
    @test "POINTS $(node_count(space)) double" in lines && "CELLS $(element_count(space)) $(9 * element_count(space))" in lines
end
