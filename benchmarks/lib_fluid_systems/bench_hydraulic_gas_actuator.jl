# 502r 양쪽 유량과 힘, 기체의 에너지와 상태량을 같은 시각에 비교한다.
module HydraulicGasActuatorBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function actuator_case(id, solver)
    file = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "double_acting_actuator_h_g.toml")
    case = load_case(file)
    speed, net = case.params["block"]
    net["linear_solver"] = solver
    parts = net["component"]
    components = Dict(part["name"] => part for part in parts)
    actuator = components["actuator"]
    if id in (1, 2, 3, 5, 6, 7, 8, 13, 14, 17)
        filter!(part -> part["name"] != "loss_a", parts)
        components["flow_a"]["nodes"][2] = "a"
        actuator["compressibility"] = false
        delete!(actuator, "dead_volume_A")
        delete!(actuator, "dead_volume_B")
        delete!(actuator, "p0_A")
    end
    if id in (2, 14, 16)
        speed["amplitude"] = -0.02
        actuator["mech_orientation"] = "negative"
    end
    if id == 3
        actuator["x0"] = 0.093834
    elseif id == 17
        actuator["environment_spec"] = "specified"
        actuator["p_environment"] = 0.0
    elseif id >= 13
        actuator["x0"] = 0.037
        actuator["piston_measurement"] = "from_zero"
    elseif id >= 5
        components["gas_supply"]["reservoir_temperature"] = 350.0
        actuator["environment_spec"] = "specified"
        actuator["p_environment"] = id == 6 ? 220000.0 : 150000.0
        if id in (7, 12)
            actuator["piston_area_A"] = id == 7 ? 0.005 : 0.007
            actuator["piston_area_B"] = 0.0054
        elseif id == 8
            components["supply"]["commanded_pressure"] = 0.0
        elseif id in (10, 11)
            actuator["p0_A"] = 1.5e6
            if id == 11
                actuator["k_sh"] = 1.25
                components["fluid"]["alpha"] = 0.005
            end
        end
    end
    return case, components
end

function compare(id, solver)
    case, parts = actuator_case(id, solver)
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_hydraulic_gas_actuator_$(lpad(id, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(ref) == (9, 101)
    @test size(y) == (8, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    signals = ("q_A", "mdot_A", "force", "position", "mdot_B", "power_B", "pressure_B", "temperature_B")
    for (i, signal) in enumerate(signals)
        target = ref[i + 1, :]
        ratio = maximum(abs, y[i, :] - target) / maximum(abs, target)
        println("HYDRAULIC_GAS_ACTUATOR $solver $id $signal simscape=$ratio")
        tolerance = i in (5, 6) ? 3e-7 : 1e-8
        if id == 3 && i == 3
            tolerance = 1e-6
        end
        @test ratio <= tolerance
    end
    actuator = parts["actuator"]
    area_a = get(actuator, "piston_area_A", 0.01)
    area_b = actuator["piston_area_B"]
    direction = id in (2, 14, 16) ? -1 : 1
    start = 13 <= id <= 16 ? 0.0 : actuator["x0"]
    travel = direction .* (start .+ 0.02 / (2π) .* (1 .- cospi.(2 .* result.t)))
    @test maximum(abs, y[4, :] - travel) < 1e-9
    @test maximum(abs, y[2, :] - 870 * y[1, :]) < 1e-12
    if !actuator["compressibility"]
        @test maximum(abs, y[1, :] - area_a * 0.02 .* sinpi.(2 .* result.t)) < 1e-12
    end
    if id != 3
        ambient = get(actuator, "p_environment", 101325.0)
        pressure = parts["supply"]["commanded_pressure"]
        loss = actuator["compressibility"] ? 2e9 : 0.0
        reaction = direction .* (area_b .* (y[7, :] .- ambient) .- area_a .* (pressure .- loss .* y[1, :]))
        @test maximum(abs, reaction - y[3, :]) < 1e-6
    end
end

@testset "502r 유압과 기체 복동 작동기" begin
    for solver in ("dense", "sparse"), id in 1:17
        @testset "$solver $id" begin
            compare(id, solver)
        end
        flush(stdout)
    end
end

end
