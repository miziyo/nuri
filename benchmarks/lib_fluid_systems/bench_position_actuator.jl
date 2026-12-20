# 502f Simscape R2026a의 단동·복동 작동기 회로. 압력, 방향, 끝단, 마찰, 로드 길이와 쿠션을 바꾼다.
module PositionActuatorBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function position_case(name, id)
    file = "$(lowercase(name))_acting_actuator_il_pb.toml"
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
    if id == 2
        blocks["speed"]["amplitude"] = -0.02
        actuator["length"] = 0.18
        if name == "Single"
            actuator["mech_orientation"] = "retraction"
        end
    elseif id == 3
        actuator["length"] = 0.193834
    elseif id == 5
        actuator["friction_spec"] = true
        actuator["pressure_spec"] = "specified"
        actuator["environment_pressure"] = 150000.0
        actuator["preload_force"] = 37.0
        actuator["Coulomb_coeff"] = 5e-6
        actuator["breakaway_velocity"] = 0.012
    elseif id == 6
        blocks["speed"]["amplitude"] = -0.02
        actuator["length"] = 0.106166
    elseif id == 7 || id == 8
        if name == "Double"
            actuator["cushion_Af_spec"] = true
            actuator["cushion_Bf_spec"] = true
            actuator["friction_spec"] = true
            actuator["length"] = id == 7 ? 0.1925 : 0.0705
        else
            actuator["cushion_spec"] = true
            actuator["length"] = id == 7 ? 0.1005 : 0.1295
            if id == 8
                blocks["speed"]["amplitude"] = -0.02
                actuator["mech_orientation"] = "retraction"
            end
        end
        if id == 8
            actuator["rod_length"] = 0.07
            actuator["stroke"] = 0.06
        end
    end
    return case
end

# 비압축성 회로의 독립 해석해. 압력에 의한 힘과 접촉력은 각각 따로 구한다.
function exact_position_state(name, id, time)
    direction = name == "Single" && id == 2 ? -1.0 : 1.0
    start = 0.02
    if id == 2 && name == "Double"
        start = 0.08
    elseif id == 3
        start = 0.093834
    elseif id == 6
        start = 0.006166
    end
    amplitude = id in (2, 6) ? -0.02 : 0.02
    velocity = direction * amplitude * sinpi(2 * time)
    position = start + direction * amplitude * (1 - cospi(2 * time)) / (2π)
    pressure_load = -0.01 * (3e6 - 101325)
    if name == "Double"
        pressure_load += 0.007 * (1.2e6 - 101325)
    end
    penetration = max(0.0, position - 0.1)
    ratio = min(1.0, penetration / 1e-4)
    contact = ratio^2 * (3 - 2 * ratio) * max(0, 1e8 * penetration + 150 * velocity)
    if position < 0
        ratio = min(1.0, -position / 1e-4)
        contact = ratio^2 * (3 - 2 * ratio) * min(0, 1e8 * position + 150 * velocity)
    end
    return (870 * 0.01 * velocity, direction * (pressure_load + contact),
        position, -870 * 0.007 * velocity)
end

@testset "502f 단동·복동 위치 기반 작동기 (IL-PB)" begin
    for name in ("Single", "Double"), id in 1:8
        @testset "$name $id" begin
            result = run_case(position_case(name, id))
            file = "simscape_lib_fluid_systems_position_actuator_$(name)_$id.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))[2:end]
            expected = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows))
            signals = ("mdot_A", "force", "position", "mdot_B")
            outputs = name == "Single" ? 3 : 4
            @test size(expected) == (outputs + 1, 101)
            @test size(result.outputs["net"]) == (outputs, 101)
            @test maximum(abs, result.t - expected[1, :]) <= 1e-12
            if id == 3
                @test maximum(result.outputs["net"][3, :]) > 0.10019
                @test maximum(result.outputs["net"][2, :]) > -9000
            elseif id == 6
                @test minimum(result.outputs["net"][3, :]) < -0.00019
                @test minimum(result.outputs["net"][2, :]) < -41000
            end
            for k in 1:outputs
                reference = expected[1 + k, :]
                difference = result.outputs["net"][k, :] - reference
                error_ratio = maximum(abs, difference) / maximum(abs, reference)
                println("POSITION_ACTUATOR $name $id $(signals[k]) simscape=$error_ratio")
                flush(stdout)
                # 접촉 시 변위 적분 오차가 강성 1e8 N/m에 비례해 힘에 나타난다.
                tolerance = id in (3, 6) && k == 2 ? 1e-6 : 1e-8
                @test error_ratio <= tolerance
                if id <= 3 || id == 6
                    exact = [exact_position_state(name, id, t)[k] for t in result.t]
                    exact_error = maximum(abs, result.outputs["net"][k, :] - exact) / maximum(abs, exact)
                    @test exact_error <= tolerance
                end
            end
        end
    end
end

end
