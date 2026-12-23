# 시간에 따라 변하는 3D 온도와 회로: 부피, 정상 상태와의 일치, 열의 저장, 유량마다의 흐름, 케이스 파일.

@testset "시간에 따라 변하는 유체와 고체의 온도" begin
    velocity, density, conductivity, specific_heat = 5e-4, 1000.0, 0.6, 2400.0
    pipe = boundary_faces(read_step(joinpath(STEP_FOLDER, "straight_pipe.step"); tolerance_m=5e-6))
    wall = read_step(joinpath(STEP_FOLDER, "pipe_wall.step"); tolerance_m=5e-6)
    ports = [NuriFlow3D.adjustable_port("in", pipe, [3]; velocity=velocity, profile=:developed), NuriFlow3D.FlowPort("out", pipe, [2]; pressure=0.0)]
    region = NuriFlow3D.FluidRegion(pipe, ports)
    settings = (nu=1e-6, density=density, reference_velocity=velocity, reference_length=0.01)
    uniform = NuriFlow3D.InternalFlowSimulation(region, 0.01 / 8; settings...)
    octree = NuriFlow3D.InternalOctreeSimulation(region, NuriFlow3D.internal_octree(region, 0.01 / 8; cells_across=8); settings...)
    fluid_heat = (conductivity=conductivity, specific_heat=specific_heat)
    source, volume = 1e5, pi * (0.008^2 - 0.005^2) * 0.04
    solid_heat = 1500.0 * 400.0
    outside = NuriHeat3D.RegionSelector(FaceRegion(boundary_faces(wall), [1]); tolerance_cells=0.0)
    problem = NuriHeat3D.HeatProblem3D(wall; conductivity_W_mK=60.0, source_W_m3=source, density_heat_capacity_J_m3K=solid_heat,
                                       boundary_conditions=[NuriHeat3D.ConvectionBC(outside, 50.0, 310.0)])
    space = NuriHeat3D.Q1Space(problem, NuriHeat3D.uniform_heat_octree(wall, 0; root_size_m=0.0015))
    for (name, simulation) in (("균일 격자", uniform), ("옥트리", octree))
        @testset "$(name)" begin
            NuriFlow3D.run_until_steady!(simulation; end_time=400.0, steady_tolerance=1e-3)
            # 포트 바깥으로 이은 칸은 부피가 0이고, 합은 관의 부피다.
            volumes = NuriFlow3D.heat_cell_volumes(simulation)
            @test all(>=(0), volumes)
            @test sum(volumes) ≈ pi * 0.005^2 * 0.04 rtol = 1e-3
            pattern, flow_rate = NuriFlow3D.flow_pattern(simulation, 1), NuriFlow3D.port_flow_rate(simulation, 1)
            @test pattern.resistance_Pa_s_m3 * flow_rate ≈ NuriFlow3D.port_pressure(simulation, 1) - NuriFlow3D.port_pressure(simulation, 2)

            heat = TransientHeat(simulation, NuriFlow3D.HeatBoundary[], 1; solid=(faces=[1], problem=problem, space=space, changes_with_time=false), fluid_heat...)
            steady = solve_conjugate_heat(simulation, NuriFlow3D.HeatBoundary[], [1], problem, space; port_temperatures=[300.0, nothing], fluid_heat...)
            start_steady!(heat, pattern, flow_rate, 300.0)
            fluid, conjugate = heat_solutions(heat, 300.0)
            # 함께 푼 정상 온도와, 벽 온도를 되풀이해 찾은 정상 온도 (작업 126)
            @test fluid.port_temperatures_K[2] ≈ steady.fluid.port_temperatures_K[2] atol = 1e-3
            @test conjugate.interface_heat_W ≈ steady.interface_heat_W rtol = 1e-4
            @test maximum(abs, conjugate.solid.temperature_K - steady.solid.temperature_K) < 2e-3
            @test abs(conjugate.solid_balance_W) < 1e-6 * steady.source_W
            # 정상 상태에서 시작하면 변하지 않는다.
            outlet, slope = advance_heat!(heat, 5.0, pattern, flow_rate, 300.0)
            @test outlet ≈ fluid.port_temperatures_K[2] atol = 1e-6
            @test 0 <= slope < 0.1

            # 고른 온도에서 시작하면 드나든 열만큼 저장된다. 오래 지나면 정상 온도가 된다.
            start_uniform!(heat, 300.0)
            before = heat_state(heat)
            @test before.stored_J ≈ 300 * (density * specific_heat * pi * 0.005^2 * 0.04 + solid_heat * volume) rtol = 2e-3
            outlet, _ = advance_heat!(heat, 5.0, pattern, flow_rate, 300.0)
            after = heat_state(heat)
            leaving = density * specific_heat * flow_rate * (outlet - 300)
            @test (after.stored_J - before.stored_J) / 5 ≈ after.heat_to_solid_W - leaving rtol = 1e-4
            foreach(_ -> advance_heat!(heat, 500.0, pattern, flow_rate, 300.0), 1:12)
            @test outlet_temperature(heat, heat.temperature_K) ≈ steady.fluid.port_temperatures_K[2] atol = 2e-3
        end
    end

    @testset "틀린 짐작 고치기" begin
        pattern, flow_rate = NuriFlow3D.flow_pattern(uniform, 1), NuriFlow3D.port_flow_rate(uniform, 1)
        flux(factors) = TransientHeat(uniform, [NuriFlow3D.HeatBoundary("wall", [1], NuriFlow3D.WallHeatFlux(500.0))], 1; factors_of_time=factors, fluid_heat...)
        right, wrong = flux(Dict(1 => t -> t / 100)), flux(Dict(1 => t -> t / 100))
        foreach(heat -> start_uniform!(heat, 300.0), (right, wrong))
        for number in 1:4
            inlet = 300.0 + number
            outlet, _ = advance_heat!(right, 30.0, pattern, flow_rate, inlet)
            guessed, slope = advance_heat!(wrong, 30.0, pattern, flow_rate, inlet + 3)
            accept_inlet!(wrong, -3.0)
            @test guessed - 3 * slope ≈ outlet atol = 1e-5
        end
        @test wrong.temperature_K ≈ right.temperature_K atol = 1e-4
        # 유량이 근사 역행렬을 새로 만들지 않을 만큼만 바뀌어도 정확히 고친다.
        for faster in (1.05, 1.15)
            outlet, _ = advance_heat!(right, 30.0, pattern, faster * flow_rate, 304.0)
            guessed, slope = advance_heat!(wrong, 30.0, pattern, faster * flow_rate, 314.0)
            accept_inlet!(wrong, -10.0)
            @test guessed - 10 * slope ≈ outlet atol = 1e-4
            @test wrong.temperature_K ≈ right.temperature_K atol = 1e-3
        end
        # 시각 180 s의 열유속은 500 × 1.8 W/m²다.
        @test heat_state(right).heat_to_fluid_W ≈ 900.0 * pi * 0.01 * 0.04 rtol = 1e-3
        @test heat_solutions(right, 304.0)[2] === nothing
        @test_throws ArgumentError advance_heat!(right, 0.0, pattern, flow_rate, 300.0)
        @test_throws ArgumentError TransientHeat(uniform, [NuriFlow3D.HeatBoundary("wall", [1], NuriFlow3D.FixedWallTemperature(300.0))], 1;
                                                 factors_of_time=Dict(1 => sin), fluid_heat...)
        still = NuriHeat3D.HeatProblem3D(wall; conductivity_W_mK=60.0)
        @test_throws ArgumentError TransientHeat(uniform, NuriFlow3D.HeatBoundary[], 1; solid=(faces=[1], problem=still, space=space, changes_with_time=false), fluid_heat...)
    end
end

@testset "고체에 닿지 않는 벽으로 들어오는 열" begin
    # U자 물길의 면 1, 4는 고체와 이어지고, 면 3은 유체에 열을 직접 준다.
    channel = boundary_faces(read_step(joinpath(STEP_FOLDER, "u_channel.step")))
    plate = read_step(joinpath(STEP_FOLDER, "u_channel_plate.step"))
    velocity, density, specific_heat, solid_heat = 0.005, 1000.0, 4000.0, 2.4e6
    ports = [NuriFlow3D.FlowPort("in", channel, [5]; velocity=velocity, profile=:developed), NuriFlow3D.FlowPort("out", channel, [2]; pressure=0.0)]
    simulation = NuriFlow3D.InternalFlowSimulation(NuriFlow3D.FluidRegion(channel, ports), 0.004 / 6; nu=1e-6, density=density, reference_velocity=velocity,
                                                   reference_length=0.004)
    NuriFlow3D.run_until_steady!(simulation; end_time=60.0, steady_tolerance=1e-3)
    problem = NuriHeat3D.HeatProblem3D(plate; conductivity_W_mK=200.0, density_heat_capacity_J_m3K=solid_heat,
        boundary_conditions=[NuriHeat3D.HeatFluxBC(NuriHeat3D.RegionSelector(FaceRegion(boundary_faces(plate), [4]); tolerance_cells=0.0), 1000.0)])
    solid = (faces=[1, 4], problem=problem, space=NuriHeat3D.Q1Space(problem, NuriHeat3D.uniform_heat_octree(plate, 0; root_size_m=0.0065)), changes_with_time=false)
    heat = TransientHeat(simulation, [NuriFlow3D.HeatBoundary("heater", [3], NuriFlow3D.WallHeatFlux(2000.0))], 1; conductivity=0.6, specific_heat=specific_heat, solid=solid)
    start_uniform!(heat, 300.0)
    before = heat_state(heat)
    pattern, flow_rate = NuriFlow3D.flow_pattern(simulation, 1), NuriFlow3D.port_flow_rate(simulation, 1)
    outlet, _ = advance_heat!(heat, 1.0, pattern, flow_rate, 300.0)
    after = heat_state(heat)
    direct = 2000.0 * sum(channel.faces[3].area_m2)
    @test direct > 0.1
    @test after.heat_entering_W ≈ after.heat_to_solid_W + direct rtol = 1e-3
    @test after.stored_J - before.stored_J ≈ after.heat_entering_W - density * specific_heat * flow_rate * (outlet - 300) rtol = 1e-4
end

@testset "유량마다의 흐름" begin
    # Δp = a V̇ + b V̇²인 흐름은 마디 사이에서도 정확하다 (마디 옆의 쉬는 구간 2 %를 빼고).
    solved = Float64[]
    pattern(flow) = NuriFlow3D.FlowPattern([1.0, flow], [1.0, -1.0], 2.0 + 3.0 * flow)
    map = FlowMap(1.0, pattern(1.0); lowest_flow_kg_s=0.1) do flow
        push!(solved, flow)
        pattern(flow)
    end
    @test flow_at!(map, 1.01)[1].resistance_Pa_s_m3 == 5.0 && isempty(solved)
    for flow in (1.2, 1.4)
        found, slope = flow_at!(map, flow)
        @test found.resistance_Pa_s_m3 ≈ 2 + 3 * flow rtol = 0.02
        @test slope ≈ 3 rtol = 0.15
        @test sum(found.port_shares) == 0
    end
    @test solved == [1.5]
    # 이어진 함수다.
    for edge in (1.02, 1.5 * 0.98)
        @test flow_at!(map, edge * (1 - 1e-9))[1].resistance_Pa_s_m3 ≈ flow_at!(map, edge * (1 + 1e-9))[1].resistance_Pa_s_m3 rtol = 1e-7
    end
    low, slope = flow_at!(map, 0.01)
    @test slope == 0
    @test low.resistance_Pa_s_m3 ≈ 2.3 rtol = 0.02
end

@testset "시간에 따라 변하는 회로의 케이스" begin
    folder = joinpath(@__DIR__, "..", "..", "..")
    function params()
        case = NuriCore.load_case(joinpath(folder, "examples", "coupling3d", "cooling_circuit_pulse.toml")).params
        case["part"]["flow"]["grid"]["cell_size"] = 0.004 / 6
        case["part"]["solid"]["mesh"] = Dict{String, Any}("surface_level" => 1)
        case["part"]["flow"]["time"] = Dict{String, Any}("steady_tolerance" => 1e-3)
        case["time"] = Dict{String, Any}("end_time" => 9.0, "step" => 0.5)
        return case
    end
    directory = mktempdir()
    case = params()
    case["output"] = Dict{String, Any}("history" => relpath(joinpath(directory, "history.csv"), folder))
    result = run_circuit_part_case(case; base_directory=folder)
    report = Dict(result.report)
    @test length(result.steps) == length(result.circuit.t) == 19
    @test [step.time_s for step in result.steps] ≈ result.circuit.t
    # 5초까지는 아무것도 변하지 않는다. 그 뒤에 열이 2배가 되고, 6초부터 펌프의 압력이 오른다.
    first_step, still, last_step = result.steps[1], result.steps[11], result.steps[end]
    @test first_step.heat_to_solid_W ≈ 24 rtol = 1e-4
    @test still.wall_temperature_max_K ≈ first_step.wall_temperature_max_K atol = 2e-3
    @test last_step.heat_to_solid_W ≈ 48 rtol = 1e-4
    @test last_step.wall_temperature_max_K > first_step.wall_temperature_max_K + 1
    @test last_step.mass_flow_kg_s > 1.6 * first_step.mass_flow_kg_s
    @test result.circuit.outputs["pump_signal"][1, end] ≈ 200
    @test [event.block for event in result.circuit.events] == ["pump_ramp", "pump_signal"]
    @test result.circuit.outputs["loop"][3, end] ≈ last_step.outlet_temperature_K atol = 0.02
    @test report["mass_flow_kg_s"] == last_step.mass_flow_kg_s
    @test report["outlet_temperature_K"] ≈ Dict(result.flow.report)["outlet_temperature_K"] atol = 0.02
    @test abs(report["stored_heat_error"]) < 0.01
    @test any(decision -> decision.name == "result.flow_change_rate", result.decisions.decisions)
    rows = readlines(joinpath(directory, "history.csv"))
    @test length(rows) == 20 && startswith(rows[1], "time_s,mass_flow_kg_s,") && endswith(rows[1], "bottom_center_temperature_K")
    @test occursin("Time: 18 steps to 9", circuit_part_summary(result))

    function wrong_case(change!)
        wrong = params()
        change!(wrong)
        @test_throws ArgumentError run_circuit_part_case(wrong; base_directory=folder)
    end
    wrong_case(wrong -> delete!(wrong["time"], "end_time"))
    wrong_case(wrong -> wrong["time"]["end"] = 3.0)
    wrong_case(wrong -> wrong["part"]["solid"]["boundary"][1]["time_profile"] = Dict{String, Any}("type" => "square"))
    wrong_case(wrong -> delete!(wrong["part"]["solid"]["material"], "density"))
    wrong_case(wrong -> wrong["part"]["solid"]["boundary"][1]["kind"] = "temperature")
    # `[time]`이 없으면 시간의 함수와 시간 기록을 쓸 수 없다.
    wrong_case(wrong -> delete!(wrong, "time"))
    wrong_case(wrong -> (delete!(wrong, "time"); delete!(wrong["part"]["solid"]["boundary"][1], "time_profile"); wrong["output"] = Dict{String, Any}("history" => "a.csv")))
end
