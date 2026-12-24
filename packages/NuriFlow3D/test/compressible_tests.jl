# 압축성 유동 시험: 정확한 Riemann 해, 비스듬한 충격파 식, 질량과 에너지 보존, 축 바꾸기, 케이스 파일.

const TEST_AIR = IdealGas(287.0, 1.4)

# Sod 문제의 정확한 값 (Toro, "Riemann Solvers" 시험 1): 왼쪽 (1, 0, 1), 오른쪽 (0.125, 0, 0.1).
# 접촉면의 압력 0.30313, 속도 0.92745, 왼쪽 밀도 0.42632, 오른쪽 밀도 0.26557
function sod_tube(axis::Int, cells::Int)
    unit_gas = IdealGas(1.0, 1.4)
    dims = ntuple(a -> a == axis ? cells : 1, 3)
    initial(x) = x[axis] < 0.5 ? (1.0, 1.0, (0.0, 0.0, 0.0)) : (0.1, 0.8, (0.0, 0.0, 0.0))
    walls = (SlipBC(), SlipBC(), SlipBC())
    simulation = CompressibleSimulation(StaggeredGrid((0.0, 0.0, 0.0), 1 / cells, dims), unit_gas, walls, walls, initial)
    while simulation.time < 0.2
        step!(simulation; dt=min(stable_gas_time_step(simulation), 0.2 - simulation.time + 1e-15))
    end
    return simulation
end

# 두께 두 배의 닫힌 상자 안에 공이 있고, 한쪽의 압력이 높다.
function closed_box_with_ball()
    walls = (SlipBC(), SlipBC(), SlipBC())
    initial(x) = x[1] < 0.3 ? (5e5, 400.0, (0.0, 0.0, 0.0)) : (1e5, 300.0, (0.0, 0.0, 0.0))
    grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / 16, (16, 16, 16))
    return CompressibleSimulation(grid, TEST_AIR, walls, walls, initial; shape=Sphere((0.6, 0.5, 0.5), 0.23))
end

compressible_case() = Dict{String, Any}(
    "gas" => Dict{String, Any}("gas_constant" => 1.0),
    "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [1.0, 0.5, 0.025]),
    "initial" => Dict{String, Any}("pressure" => 1.0, "temperature" => 1.0, "velocity" => [3.55, 0.0, 0.0]),
    "boundary" => Dict{String, Any}("x_min" => Dict{String, Any}("type" => "inflow", "velocity" => [3.55, 0.0, 0.0], "temperature" => 1.0, "pressure" => 1.0), "x_max" => "outflow"),
    "grid" => Dict{String, Any}("cell_size" => 0.025),
    "time" => Dict{String, Any}("end_time" => 0.1),
)

@testset "압축성 유동" begin
    @testset "Sod 충격파 관의 정확한 해" begin
        along_x = sod_tube(1, 200)
        # 접촉면의 자리 x = 0.5 + 0.92745 · 0.2 = 0.685, 충격파 0.850
        left = gas_state_at(along_x, (0.6, 0.0, 0.0))
        right = gas_state_at(along_x, (0.77, 0.0, 0.0))
        @test left.pressure ≈ 0.30313 rtol = 2e-3
        @test right.pressure ≈ 0.30313 rtol = 2e-3
        @test right.velocity[1] ≈ 0.92745 rtol = 2e-3
        @test left.density ≈ 0.42632 rtol = 5e-3
        @test right.density ≈ 0.26557 rtol = 5e-3
        shock = only(x for x in 0.7:0.001:0.95 if gas_state_at(along_x, (x, 0.0, 0.0)).pressure > 0.2 >= gas_state_at(along_x, (x + 0.001, 0.0, 0.0)).pressure)
        @test shock ≈ 0.8504 atol = 0.005
        for axis in 2:3
            other = sod_tube(axis, 200)
            point = ntuple(a -> a == axis ? 0.77 : 0.0, 3)
            state = gas_state_at(other, point)
            @test state.density ≈ right.density rtol = 1e-12
            @test state.velocity[axis] ≈ right.velocity[1] rtol = 1e-12
        end
    end

    @testset "닫힌 상자 안의 공: 질량과 에너지 보존" begin
        simulation = closed_box_with_ball()
        before = gas_totals(simulation)
        @test before.mass > 0
        open_volume = sum(simulation.fraction[cell] for cell in NuriFlow3D.gas_cells(simulation.grid)) / 16^3
        @test open_volume ≈ 1 - 4 / 3 * pi * 0.23^3 rtol = 2e-3
        for _ in 1:40
            step!(simulation)
        end
        after = gas_totals(simulation)
        @test after.mass ≈ before.mass rtol = 1e-12
        @test after.energy ≈ before.energy rtol = 1e-12
        # y와 z로 대칭인 문제다. 옆으로 미는 힘은 0이고 앞으로 미는 힘은 충격파가 지나간 뒤 양수다.
        force = gas_body_force(simulation)
        @test abs(force[2]) < 1e-3 * abs(force[1])
        @test abs(force[3]) < 1e-3 * abs(force[1])
    end

    @testset "멈춘 기체는 몸이 있어도 그대로다" begin
        walls = (SlipBC(), SlipBC(), SlipBC())
        still(x) = (1e5, 300.0, (0.0, 0.0, 0.0))
        simulation = CompressibleSimulation(StaggeredGrid((0.0, 0.0, 0.0), 0.1, (10, 10, 10)), TEST_AIR, walls, walls, still; shape=Sphere((0.52, 0.47, 0.5), 0.23))
        for _ in 1:5
            step!(simulation)
        end
        speeds = [maximum(abs, simulation.primitive[cell][2:4]) for cell in NuriFlow3D.gas_cells(simulation.grid) if simulation.fraction[cell] > 0]
        @test maximum(speeds) < 1e-9
        @test all(abs.(gas_body_force(simulation)) .< 1e-6)
    end

    @testset "15° 쐐기의 충격파" begin
        # θ-β-M 식: Mach 5, 15°에서 압력 비 4.781, 밀도 비 2.753
        params = compressible_case()
        params["initial"]["velocity"] = [5 * sqrt(1.4), 0.0, 0.0]
        params["boundary"]["x_min"]["velocity"] = [5 * sqrt(1.4), 0.0, 0.0]
        params["time"]["end_time"] = 0.6
        params["report"] = Dict{String, Any}("probes" => [Dict{String, Any}("name" => "shocked", "point" => [0.8, 0.27, 0.0125])])
        # 쐐기는 원점을 지나는 15° 평면의 아래쪽이다: 큰 원기둥이 아니라 삼각형 그물로 만든다.
        corners = [(0.0, 0.0), (2.0, 0.0), (2.0, 2 * tand(15.0))]
        points = [NuriGeometry.point3((x, y, z)) for z in (-1.0, 1.0) for (x, y) in corners]
        faces = [(1, 3, 2), (4, 5, 6), (1, 2, 5), (1, 5, 4), (2, 3, 6), (2, 6, 5), (3, 1, 4), (3, 4, 6)]
        mktempdir() do folder
            write_stl(joinpath(folder, "wedge.stl"), TriangleMesh(points, faces))
            params["geometry"] = Dict{String, Any}("stl" => "wedge.stl")
            params["output"] = Dict{String, Any}("vtk" => "wedge.vtk")
            result = run_flow3d(params; base_directory=folder)
            report = Dict(result.report)
            @test result.simulation isa CompressibleSimulation
            @test report["shocked_pressure_Pa"] ≈ 4.781 rtol = 0.02
            @test report["shocked_density_kg_m3"] ≈ 2.753 rtol = 0.03
            @test report["body_force_y_N"] < 0
            lines = readlines(joinpath(folder, "wedge.vtk"))
            @test "SCALARS mach double 1" in lines
            @test occursin("cells, h = 0.025 m", flow3d_summary(result))
        end
    end

    @testset "케이스 파일의 자동 설정과 오류" begin
        result = run_flow3d(compressible_case())
        @test result.simulation.grid.dims == (40, 20, 1)
        # 처음부터 고른 흐름은 그대로 남는다.
        @test Dict(result.report)["max_mach"] ≈ 3.55 / sqrt(1.4) rtol = 1e-12
        automatic = compressible_case()
        delete!(automatic, "grid")
        delete!(automatic, "time")
        automatic["domain"]["upper"] = [1.0, 0.0125, 0.0125]
        result = run_flow3d(automatic)
        @test result.simulation.grid.dims == (80, 1, 1)
        @test result.simulation.time ≈ 5 / (3.55 + sqrt(1.4)) rtol = 1e-9
        for (change, message) in ((params -> params["fluid"] = Dict{String, Any}("viscosity" => 1.0), "does not support the table(s) fluid"),
                                  (params -> delete!(params, "initial"), "needs a [initial] table"),
                                  (params -> params["boundary"]["y_min"] = "wall", "available: slip, inflow, outflow"),
                                  (params -> params["initial"]["pressure"] = -1.0, "pressure must be positive"),
                                  (params -> params["time"]["cfl"] = 2.0, "time.cfl must be between 0 and 1"))
            params = compressible_case()
            change(params)
            problem = try
                run_flow3d(params)
                nothing
            catch caught
                caught
            end
            @test problem isa ArgumentError && occursin(message, problem.msg)
        end
    end
end
