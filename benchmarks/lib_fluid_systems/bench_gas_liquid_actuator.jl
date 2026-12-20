# 502h 압축성 등온 액체와 기체 챔버의 운동 및 에너지 전달을 한 회로에서 검증한다.
module GasLiquidActuatorBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function gas_liquid_case(id; reference_mode=false)
    file = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "double_acting_actuator_g_il.toml")
    case = load_case(file)
    if id == 4
        return case
    end
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = blocks["net"]["component"]
    filter!(part -> part["name"] != "loss_a", parts)
    components = Dict(part["name"] => part for part in parts)
    components["flow_a"]["nodes"][2] = "a"
    actuator = components["actuator"]
    actuator["dynamic_compressibility"] = false
    actuator["dead_volume_A"] = 1e-5
    actuator["dead_volume_B"] = 1e-5
    if id == 2
        blocks["speed"]["amplitude"] = -0.02
        actuator["mech_orientation"] = "negative"
        actuator["x0"] = -0.02
    elseif id == 3
        actuator["x0"] = 0.093834
    elseif id >= 5
        components["gas_supply"]["reservoir_temperature"] = 350.0
        actuator["environment_spec_A"] = "specified"
        actuator["environment_spec_B"] = "specified"
        actuator["environment_p_A"] = 150000.0
        actuator["environment_p_B"] = 120000.0
        if id == 6
            actuator["environment_p_B"] = 220000.0
        elseif id == 7
            actuator["environment_spec_A"] = "atmospheric"
        elseif id == 8
            actuator["environment_spec_B"] = "atmospheric"
        elseif id == 9
            actuator["environment_p_A"] = 200000.0
            actuator["environment_p_B"] = 220000.0
            actuator["piston_area_B"] = 0.0054
        end
        if reference_mode
            actuator["environment_model"] = "simscape_r2026a"
        end
    end
    return case
end

@testset "502h 등온 액체와 기체 복동 작동기 (G-IL)" begin
    signals = ("mdot_A", "force", "position", "mdot_B", "power_B", "pressure_B", "temperature_B")
    for id in 1:9
        @testset "회로 $id" begin
            result = run_case(gas_liquid_case(id; reference_mode=true))
            outputs = result.outputs["net"]
            file = "simscape_lib_fluid_systems_gas_liquid_actuator_$id.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))[2:end]
            expected = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows))
            @test size(expected) == (8, 101)
            @test size(outputs) == (7, 101)
            @test maximum(abs, result.t - expected[1, :]) <= 1e-12
            for (i, signal) in enumerate(signals)
                reference = expected[1 + i, :]
                error_ratio = maximum(abs, outputs[i, :] - reference) / maximum(abs, reference)
                println("GAS_LIQUID_ACTUATOR $id $signal simscape=$error_ratio")
                flush(stdout)
                # 기체의 대류 유량은 059c G1과 같은 한계로 비교한다.
                tolerance = i in (4, 5) ? 3e-7 : 1e-8
                if id == 3 && i == 2
                    tolerance = 1e-6
                end
                @test error_ratio <= tolerance
            end
            if id != 4
                @test maximum(abs, outputs[1, :] - 0.174 .* sinpi.(2 .* result.t)) < 1e-12
                if id != 3
                    direction = id == 2 ? -1 : 1
                    # 독립 환경 압력 모드는 압력과 면적의 힘 평형으로 따로 판정한다.
                    independent = id >= 5 ? run_case(gas_liquid_case(id)).outputs["net"] : outputs
                    ambient_a = id in (5, 6, 8) ? 150000 : 101325
                    ambient_b = id in (5, 7) ? 120000 : 101325
                    area_b = id == 9 ? 0.0054 : 0.007
                    if id == 9
                        ambient_a = 200000
                    end
                    if id in (6, 9)
                        ambient_b = 220000
                    end
                    reaction = direction .* (area_b .* (independent[6, :] .- ambient_b) .- 0.01 * (3e6 - ambient_a))
                    @test maximum(abs, reaction - independent[2, :]) < 1e-6
                    if id >= 5
                        @test maximum(abs, independent[2, :] - outputs[2, :]) > 100
                        @test independent[[1, 3, 4, 5, 6, 7], :] ≈ outputs[[1, 3, 4, 5, 6, 7], :] rtol=1e-9
                    end
                end
            end
        end
    end
end

end
