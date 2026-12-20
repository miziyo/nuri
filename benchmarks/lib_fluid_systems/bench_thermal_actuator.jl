# 502i Simscape R2026a의 단동·복동 작동기 회로. 압력, 방향, 끝단, 마찰, 공칭 상태과 쿠션을 바꾼다.
module ThermalActuatorBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function thermal_case(name, id)
    file = "$(lowercase(name))_acting_actuator_tl.toml"
    example = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file)
    case = load_case(example)
    if id == 4
        return case
    end
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = blocks["net"]["component"]
    filter!(part -> !startswith(part["name"], "loss_"), parts)
    components = Dict(part["name"] => part for part in parts)
    components["flow_a"]["nodes"][2] = "a"
    if name == "Double"
        components["flow_b"]["nodes"][2] = "b"
    end
    actuator = components["actuator"]
    actuator["dynamic_compressibility"] = false
    # 보조 압력의 초기값은 0초에 연결된 각 저장조의 압력이다.
    if name == "Double"
        actuator["dead_volume_A"] = 1e-5
        actuator["dead_volume_B"] = 1e-5
        actuator["T0_A"] = 293.15
        actuator["T0_B"] = 293.15
    else
        actuator["dead_volume"] = 1e-5
        actuator["T0"] = 293.15
    end
    if id == 2
        blocks["speed"]["amplitude"] = -0.02
        actuator["mech_orientation"] = "negative"
        actuator["x0"] = -0.02
    elseif id == 3
        actuator["x0"] = 0.093834
    elseif id == 5
        actuator["friction_spec"] = true
        actuator["environment_spec"] = "specified"
        actuator["environment_pressure"] = 150000.0
        actuator["preload_force"] = 37.0
        actuator["Coulomb_coeff"] = 5e-6
        actuator["breakaway_velocity"] = 0.012
    elseif id == 6
        if name == "Double"
            actuator["p_nominal_A"] = 2e6
            actuator["p_nominal_B"] = 1.5e6
            actuator["T_nominal_A"] = 315.0
            actuator["T_nominal_B"] = 320.0
            actuator["T0_A"] = 315.0
            actuator["T0_B"] = 320.0
        else
            actuator["p_nominal"] = 2e6
            actuator["T_nominal"] = 315.0
            actuator["T0"] = 315.0
        end
    elseif id == 7
        if name == "Double"
            actuator["cushion_A_spec"] = true
            actuator["cushion_B_spec"] = true
            actuator["friction_spec"] = true
            actuator["x0"] = 0.0925
        else
            actuator["cushion_spec"] = true
            actuator["x0"] = 0.0005
        end
    end
    return case
end

@testset "502i 열액체 직선 작동기 (TL)" begin
    for name in ("Single", "Double"), id in 1:7
        @testset "$name $id" begin
            result = run_case(thermal_case(name, id))
            file = "simscape_lib_fluid_systems_thermal_actuator_$(name)_$id.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))[2:end]
            expected = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows))
            signals = ("mdot_A", "power_A", "force", "position", "mdot_B", "power_B")
            count = name == "Single" ? 4 : 6
            outputs = result.outputs["net"]
            @test size(expected) == (count + 1, 101)
            @test size(outputs) == (count, 101)
            @test maximum(abs, result.t - expected[1, :]) <= 1e-12
            for i in 1:count
                reference = expected[1 + i, :]
                error_ratio = maximum(abs, outputs[i, :] - reference) / maximum(abs, reference)
                println("THERMAL_ACTUATOR $name $id $(signals[i]) simscape=$error_ratio")
                flush(stdout)
                tolerance = id == 3 && i == 3 ? 1e-6 : 5e-8
                @test error_ratio <= tolerance
            end
            if id != 4
                # 초기 밀도와 상관없이 두 챔버의 부피 변화율은 면적비로 결정된다.
                @test outputs[1, :] ≈ maximum(outputs[1, :]) .* sinpi.(2 .* result.t) atol=1e-11
                if name == "Double" && id != 6
                    @test outputs[5, :] ≈ -0.7 .* outputs[1, :] atol=1e-11
                end
            end
            if id == 3
                @test maximum(outputs[4, :]) > 0.10019
            end
        end
    end
end

end
