# 1D 회로와 3D 부품을 잇는 부분: 식으로 만든 부품과 회로로 번갈아 풀기 검사, 닫힌 회로의 균형, 케이스 파일 오류.
import NuriNetwork

@testset "번갈아 풀기" begin
    # 부품: Δp = a ṁ + b ṁ², Q = hA (T_벽 − T). 회로: 펌프 압력 Δp + r ṁ = P, 부품에 들어가는 온도 T = 290 + c Q.
    linear, quadratic, conductance, wall, pump, line, warming = 1e5, 4e7, 2.0, 350.0, 500.0, 1e5, 0.1
    drop(flow) = linear * flow + quadratic * flow^2
    calls = Ref(0)
    function solve_part(flow, temperature)
        calls[] += 1
        return PartState(drop(flow), conductance * (wall - temperature), -conductance)
    end
    function solve_circuit!(; pressure_drop_Pa, resistance_Pa_s_kg, mass_flow_kg_s, heat_W, heat_slope_W_K, inlet_temperature_K)
        flow = (pump - pressure_drop_Pa + resistance_Pa_s_kg * mass_flow_kg_s) / (line + resistance_Pa_s_kg)
        temperature = (290 + warming * (heat_W - heat_slope_W_K * inlet_temperature_K)) / (1 - warming * heat_slope_W_K)
        heat = heat_W + heat_slope_W_K * (temperature - inlet_temperature_K)
        return CircuitState(flow, temperature, temperature + heat / (4180 * flow), 1e5 + pump - line * flow, 1e5)
    end
    exact_flow = (-(linear + line) + sqrt((linear + line)^2 + 4 * quadratic * pump)) / (2 * quadratic)
    exact_temperature = (290 + warming * conductance * wall) / (1 + warming * conductance)
    for (flow, temperature) in ((1e-4, 280.0), (1e-2, 340.0))
        calls[] = 0
        history = couple_circuit(solve_part, solve_circuit!, flow, temperature)
        @test last(history).circuit.mass_flow_kg_s ≈ exact_flow rtol = 1e-3
        @test last(history).circuit.inlet_temperature_K ≈ exact_temperature rtol = 1e-9
        @test length(history) == calls[] <= 7
        @test last(history).flow_mismatch < 1e-3 && last(history).temperature_mismatch < 1e-3
    end
    @test_throws ArgumentError couple_circuit(solve_part, solve_circuit!, 0.0, 300.0)
    @test_throws ErrorException couple_circuit(solve_part, solve_circuit!, 1e-2, 300.0; max_iterations=1)
    @test_throws ErrorException couple_circuit((flow, temperature) -> PartState(-1.0, 0.0, 0.0), solve_circuit!, 1e-3, 300.0)
    @test_throws ErrorException couple_circuit(solve_part, (; law...) -> CircuitState(-1e-3, 300.0, 300.0, 1e5, 1e5), 1e-3, 300.0)
end

@testset "1D 회로와 3D 관의 케이스" begin
    folder = joinpath(@__DIR__, "..", "..", "..")
    pump_pressure = 80.0
    component(name, type, nodes; values...) =
        Dict{String, Any}("name" => name, "type" => type, "nodes" => nodes, (String(key) => value for (key, value) in values)...)
    # 펌프 → 3D 관 (벽이 320 K인 곳과 열을 주고받음) → 벽이 293.15 K인 1D 관 → 펌프. 탱크는 압력만 정한다.
    function closed_circuit(; pump_pressure=pump_pressure, diameter=0.004)
        area = pi * diameter^2 / 4
        components = Any[component("tank", "reservoir_tl", ["n1"]; area=area),
            component("pump", "pressure_source_tl", ["n1", "n2"]; source_type="constant", pressure_differential=pump_pressure, power_spec="none", area=area),
            component("part", "external_part_tl", ["n2", "n3"]; area=area),
            component("exchanger", "pipe_tl", ["n3", "n1", "cold"]; length=1.0, area=area, Dh=diameter, length_add=0.0),
            component("exchanger_heat", "heat_flow_rate_sensor", ["cold", "ambient"]),
            component("ambient", "temperature_source", ["ambient"]; temperature=293.15)]
        ports = Any[Dict{String, Any}("name" => "in", "type" => "inflow", "faces" => [3], "velocity" => 0.004, "temperature" => 293.15),
                    Dict{String, Any}("name" => "out", "type" => "pressure", "faces" => [2])]
        flow = Dict{String, Any}("geometry" => Dict{String, Any}("step" => "examples/step/straight_pipe.step"), "port" => ports,
            "heat" => Any[Dict{String, Any}("kind" => "convection", "h" => 100.0, "ambient" => 320.0, "faces" => [1])],
            "grid" => Dict{String, Any}("type" => "uniform", "cell_size" => 0.01 / 8))
        block = Dict{String, Any}("name" => "loop", "type" => "physical_network", "component" => components)
        return Dict{String, Any}("circuit" => Dict{String, Any}("block" => Any[block]), "part" => Dict{String, Any}("flow" => flow))
    end

    result = run_circuit_part_case(closed_circuit(); base_directory=folder)
    outputs = result.circuit.outputs["loop"][:, end]
    report, flow = Dict(result.report), Dict(result.flow.report)
    @test report["heat_to_fluid_W"] > 0.5
    @test outputs[7] ≈ outputs[6] rtol = 1e-3                                 # 열교환기가 버린 열 = 부품이 준 열
    @test report["heat_to_fluid_W"] ≈ outputs[6] rtol = 2e-3
    @test last(result.history).part.heat_slope_W_K < 0
    @test flow["in_flow_rate_m3_s"] * result.flow.simulation.density ≈ report["mass_flow_kg_s"] rtol = 1e-3
    @test flow["in_temperature_K"] ≈ report["inlet_temperature_K"] atol = 1e-3
    @test flow["out_temperature_K"] ≈ report["outlet_temperature_K"] rtol = 1e-4
    @test report["pressure_drop_Pa"] < 0.05 * pump_pressure
    @test occursin("Coupling: $(length(result.history)) solves", circuit_part_summary(result))

    # 펌프가 세면 난류다. 처음 짐작이 층류여도 회로가 준 유량에서 난류 모형을 켠다.
    result = run_circuit_part_case(closed_circuit(; pump_pressure=1000.0, diameter=0.01); base_directory=folder)
    simulation, report, outputs = result.flow.simulation, Dict(result.report), result.circuit.outputs["loop"][:, end]
    @test NuriFlow3D.solves_turbulence(simulation)
    @test NuriFlow3D.largest_reynolds(result.flow) > 5000
    @test outputs[7] ≈ outputs[6] rtol = 1e-3
    @test report["heat_to_fluid_W"] ≈ outputs[6] rtol = 2e-3
    @test NuriFlow3D.port_flow_rate(simulation, 1) * simulation.density ≈ report["mass_flow_kg_s"] rtol = 1e-3
    # 회로가 준 유량을 바로 준 3D 풀이와 압력 강하가 같다.
    alone = closed_circuit()["part"]["flow"]
    alone["port"][1]["velocity"] = report["mass_flow_kg_s"] / (simulation.density * simulation.region.ports[1].area_m2)
    alone["fluid"] = Dict{String, Any}("density" => simulation.density, "viscosity" => simulation.nu, "conductivity" => 0.6, "specific_heat" => 4180.0)
    single = Dict(NuriFlow3D.run_flow3d_internal(alone; base_directory=folder).report)
    @test single["pressure_drop_in_to_out_Pa"] ≈ report["pressure_drop_Pa"] rtol = 5e-3

    # 처음 흐름이 정상에 닿지 않으면, 유량의 어긋남이 허용 안이어도 그 흐름을 답으로 쓰지 않는다.
    unsteady = closed_circuit()
    unsteady["part"]["flow"]["time"] = Dict{String, Any}("end_time" => 0.05)
    unsteady["coupling"] = Dict{String, Any}("tolerance" => 1e3)
    @test_throws ErrorException run_circuit_part_case(unsteady; base_directory=folder)

    function wrong_case(change!)
        params = closed_circuit()
        change!(params)
        @test_throws ArgumentError run_circuit_part_case(params; base_directory=folder)
    end
    wrong_case(params -> delete!(params, "circuit"))
    wrong_case(params -> delete!(params, "part"))
    wrong_case(params -> params["part"]["name"] = "pipe")
    wrong_case(params -> params["part"]["component"] = "pump")
    wrong_case(params -> params["part"]["interface"] = Dict{String, Any}())
    wrong_case(params -> params["part"]["flow"]["fluid"] = Dict{String, Any}())
    wrong_case(params -> delete!(params["part"]["flow"], "heat"))
    wrong_case(params -> delete!(params["part"]["flow"]["port"][1], "temperature"))
    wrong_case(params -> pop!(params["part"]["flow"]["port"]))
    wrong_case(params -> params["circuit"]["simulation"] = Dict{String, Any}("t_end" => 10.0))
    wrong_case(params -> deleteat!(params["circuit"]["block"][1]["component"], 3))
end
