# NuriCoupling3D 단위 테스트: 유체와 고체를 이은 열전달의 균형, 한계값, 케이스 파일, 포트 값 바꾸기.
using Test
import NuriCore
import NuriFlow3D
import NuriHeat3D
using NuriCoupling3D
using NuriGeometry

const STEP_FOLDER = joinpath(@__DIR__, "..", "..", "..", "examples", "step")

@testset "NuriCoupling3D" begin
    # 지름 10 mm, 길이 40 mm인 물길과 바깥지름 16 mm인 관 벽
    velocity, density, viscosity, conductivity, specific_heat = 5e-4, 1000.0, 1e-6, 0.6, 2400.0      # Pe = 20
    pipe = boundary_faces(read_step(joinpath(STEP_FOLDER, "straight_pipe.step"); tolerance_m=5e-6))
    wall = read_step(joinpath(STEP_FOLDER, "pipe_wall.step"); tolerance_m=5e-6)
    solid_faces = boundary_faces(wall)
    on_faces(numbers) = NuriHeat3D.RegionSelector(FaceRegion(solid_faces, numbers); tolerance_cells=0.0)
    problem_with(conditions...; ratio=300.0, source=0.0) =
        NuriHeat3D.HeatProblem3D(wall; conductivity_W_mK=ratio * conductivity, boundary_conditions=[conditions...], source_W_m3=source)
    tree = NuriHeat3D.uniform_heat_octree(wall, 0; root_size_m=0.0015)
    fluid_heat = (conductivity=conductivity, specific_heat=specific_heat)
    settings = (nu=viscosity, density=density, reference_velocity=velocity, reference_length=0.01)
    ports = [NuriFlow3D.adjustable_port("in", pipe, [3]; velocity=velocity, profile=:developed), NuriFlow3D.FlowPort("out", pipe, [2]; pressure=0.0)]
    region = NuriFlow3D.FluidRegion(pipe, ports)
    uniform = NuriFlow3D.InternalFlowSimulation(region, 0.01 / 8; settings...)
    octree = NuriFlow3D.InternalOctreeSimulation(region, NuriFlow3D.internal_octree(region, 0.01 / 8; cells_across=8); settings...)
    solve(simulation, problem; temperatures=[300.0, nothing], boundaries=NuriFlow3D.HeatBoundary[]) =
        solve_conjugate_heat(simulation, boundaries, touching_faces(simulation, wall), problem, NuriHeat3D.Q1Space(problem, tree);
                             port_temperatures=temperatures, fluid_heat...)

    for (name, simulation) in (("균일 격자", uniform), ("옥트리", octree))
        @testset "$(name)" begin
            NuriFlow3D.run_until_steady!(simulation; end_time=400.0, steady_tolerance=1e-3)
            @test touching_faces(simulation, wall) == [1]

            # 바깥 면의 온도가 들어오는 유체와 같으면 열이 흐르지 않는다.
            same = solve(simulation, problem_with(NuriHeat3D.TemperatureBC(on_faces([1]), 300.0)))
            @test abs(same.interface_heat_W) < 1e-7
            @test all(value -> abs(value - 300) < 1e-6, same.solid.temperature_K)

            # 열이 잘 통하는 고체의 바깥 면이 400 K이면 유체의 벽이 400 K인 것과 거의 같다.
            hot = solve(simulation, problem_with(NuriHeat3D.TemperatureBC(on_faces([1]), 400.0); ratio=1e5))
            alone = NuriFlow3D.solve_internal_heat(simulation, [NuriFlow3D.HeatBoundary("wall", [1], NuriFlow3D.FixedWallTemperature(400.0))];
                                                   port_temperatures=[300.0, nothing], fluid_heat...)
            @test hot.fluid.port_temperatures_K[2] ≈ alone.port_temperatures_K[2] rtol = 1e-5
            @test hot.interface_heat_W ≈ alone.wall_heat_W[1] rtol = 1e-3

            # 고체에서 나는 열은 모두 유체로 간다.
            power = solve(simulation, problem_with(; source=1e6))
            volume = pi * (0.008^2 - 0.005^2) * 0.04
            @test power.source_W ≈ 1e6 * volume rtol = 2e-3
            @test power.interface_heat_W ≈ power.source_W rtol = 1e-6
            carried = density * specific_heat * NuriFlow3D.port_flow_rate(simulation, 1)
            @test power.fluid.port_temperatures_K[2] ≈ 300 + power.source_W / carried rtol = 1e-5
            @test power.temperature_gap_K < 1e-3
        end
    end

    @testset "난류" begin
        # 고체에서 나는 열은 모두 유체로 가고, 열이 잘 통하는 고체는 온도를 준 벽과 같다. 흐름은 정상에 닿지 않아도 된다.
        speed = 1.0
        inlet = NuriFlow3D.FlowPort("in", pipe, [3]; velocity=speed, profile=:developed)
        turbulent = NuriFlow3D.InternalFlowSimulation(NuriFlow3D.FluidRegion(pipe, [inlet, ports[2]]), 0.01 / 8; nu=1e-7, density=density,
                                                      reference_velocity=speed, reference_length=0.01, turbulence=true)
        NuriFlow3D.run_until_steady!(turbulent; end_time=0.04)
        power = solve(turbulent, problem_with(; source=1e8))
        @test power.interface_heat_W ≈ power.source_W rtol = 1e-6
        @test power.temperature_gap_K < 1e-3
        hot = solve(turbulent, problem_with(NuriHeat3D.TemperatureBC(on_faces([1]), 400.0); ratio=1e7))
        alone = NuriFlow3D.solve_internal_heat(turbulent, [NuriFlow3D.HeatBoundary("wall", [1], NuriFlow3D.FixedWallTemperature(400.0))];
                                               port_temperatures=[300.0, nothing], fluid_heat...)
        @test hot.interface_heat_W ≈ alone.wall_heat_W[1] rtol = 1e-3
    end

    @testset "경계마다 들어오는 열" begin
        cooled = solve(uniform, problem_with(NuriHeat3D.ConvectionBC(on_faces([1]), 500.0, 280.0), NuriHeat3D.HeatFluxBC(on_faces([2]), 1e4); ratio=3.0))
        @test cooled.solid_heat_W[2] ≈ 1e4 * pi * (0.008^2 - 0.005^2) rtol = 2e-3
        @test cooled.solid_heat_W[1] < 0
        @test abs(cooled.solid_balance_W) < 1e-6
        @test sum(cooled.solid_heat_W) ≈ cooled.interface_heat_W rtol = 1e-4
    end

    @testset "포트 값을 읽고 바꾸기" begin
        # 1D 회로가 유량을 두 배로 바꾸는 경우: 같은 열을 받으면 온도가 절반만 오른다.
        problem = problem_with(; source=1e6)
        first_result = solve(uniform, problem)
        before = NuriFlow3D.port_states(first_result.fluid)
        @test before[1].name == "in" && before[1].temperature_K ≈ 300 && before[1].flow_rate_m3_s > 0
        NuriFlow3D.set_port!(uniform, 1; flow_rate=2 * velocity * ports[1].area_m2)
        NuriFlow3D.run_until_steady!(uniform; end_time=uniform.time + 400.0, steady_tolerance=1e-3)
        after = NuriFlow3D.port_states(solve(uniform, problem; temperatures=[310.0, nothing]).fluid)
        @test after[1].flow_rate_m3_s ≈ 2 * before[1].flow_rate_m3_s rtol = 1e-6
        @test after[1].flow_rate_m3_s ≈ -after[2].flow_rate_m3_s rtol = 1e-4
        @test after[1].pressure_Pa ≈ 2 * before[1].pressure_Pa rtol = 0.02
        @test after[2].temperature_K - 310 ≈ (before[2].temperature_K - 300) / 2 rtol = 1e-4
        @test_throws ArgumentError NuriFlow3D.set_port!(uniform, 1; pressure=1.0)
        @test_throws ArgumentError NuriFlow3D.set_port!(uniform, 2; pressure=1.0)
        @test NuriFlow3D.port_states(uniform)[1].temperature_K === nothing
    end

    @testset "잘못된 입력" begin
        # 고체의 조건이 유체와 닿는 면을 덮는다.
        @test_throws ArgumentError solve(uniform, problem_with(NuriHeat3D.TemperatureBC(NuriHeat3D.AllBoundary(), 400.0)))
        # 일부만 덮어도 안 된다.
        part = NuriHeat3D.RegionSelector(NuriGeometry.Box((0.004, 0.0, 0.0), (0.008, 0.012, 0.012)))
        @test_throws ArgumentError solve(uniform, problem_with(NuriHeat3D.HeatFluxBC(part, 10.0)))
        far = NuriGeometry.Box((1.0, 1.0, 1.0), (0.1, 0.1, 0.1))
        @test_throws ArgumentError touching_faces(uniform, far)
        half = ShapeDifference(NuriGeometry.Box((0.01, 0.0, 0.0), (0.02, 0.1, 0.1)), NuriGeometry.Cylinder((0.02, 0.0, 0.0), (1.0, 0.0, 0.0), 0.005, 0.1))
        @test_throws ArgumentError touching_faces(uniform, half)
    end

    @testset "케이스 파일" begin
        folder = joinpath(@__DIR__, "..", "..", "..")
        params() = NuriCore.load_case(joinpath(folder, "examples", "coupling3d", "cooling_plate.toml")).params
        coarse = params()
        coarse["flow"]["grid"] = Dict{String, Any}("cell_size" => 0.01 / 8)
        directory = mktempdir()
        coarse["flow"]["output"] = Dict{String, Any}("vtk" => relpath(joinpath(directory, "water.vtk"), folder))
        coarse["solid"]["output"] = Dict{String, Any}("vtk" => relpath(joinpath(directory, "plate.vtk"), folder))
        result = run_conjugate_heat_case(coarse; base_directory=folder)
        flow, solid = Dict(result.flow.report), Dict(result.solid_report)
        @test solid["solid_boundary1_heat_W"] ≈ 24 rtol = 1e-6
        @test flow["interface_heat_W"] ≈ 24 rtol = 1e-5
        @test flow["outlet_temperature_K"] ≈ 293.15 + 24 / (1000 * 4200 * flow["inlet_flow_rate_m3_s"]) rtol = 1e-5
        @test solid["solid_surface_temperature_min_K"] < solid["bottom_center_temperature_K"] < solid["solid_surface_temperature_max_K"]
        @test any(decision -> decision.name == "interface.flow_faces" && decision.value == [1], result.decisions.decisions)
        @test occursin("solid_to_fluid_heat_W = 24", conjugate_heat_summary(result))
        @test startswith(read(joinpath(directory, "plate.vtk"), String), "# vtk DataFile")
        @test occursin("SCALARS temperature", read(joinpath(directory, "water.vtk"), String))

        missing_solid = params()
        delete!(missing_solid, "solid")
        unknown_key = params()
        unknown_key["solid"]["goal"] = Dict{String, Any}()
        refined = params()
        refined["solid"]["mesh"] = Dict{String, Any}("goal_refinement" => true)
        misspelled = params()
        misspelled["interface"]["faces"] = Any[1]
        cold = params()
        foreach(key -> delete!(cold["flow"]["fluid"], key), ("conductivity", "specific_heat"))
        for wrong in (missing_solid, unknown_key, refined, misspelled, cold)
            @test_throws ArgumentError run_conjugate_heat_case(wrong; base_directory=folder)
        end
    end

    include("circuit_part_tests.jl")
    include("transient_tests.jl")
end
