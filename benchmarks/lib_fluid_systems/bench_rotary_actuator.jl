# 502d Simscape R2026a의 단동·복동 작동기 회로. 시작각과 방향, 끝단 충돌, 압축성을 바꾼다.
module RotaryActuatorBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function rotary_case(name, id)
    file = "$(lowercase(name))_acting_rotary_actuator_il.toml"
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
        blocks["speed"]["amplitude"] = -2.0
        actuator["mech_orientation"] = "negative"
        actuator["theta0"] = -0.2
    elseif id == 3
        actuator["theta0"] = 4.36538
    end
    return case
end

# 비압축성 회로의 독립 해석해. 압력 토크와 접촉 토크는 각각 따로 구한다.
function exact_rotary_state(name, id, time)
    direction = id == 2 ? -1.0 : 1.0
    start = id == 3 ? 4.36538 : 0.2
    velocity = 2 * sinpi(2 * time)
    position = start + (1 - cospi(2 * time)) / π
    pressure_load = -1e-4 * (3e6 - 101325)
    if name == "Double"
        pressure_load += 7e-5 * (1.2e6 - 101325)
    end
    penetration = max(0.0, position - 5.0)
    ratio = min(1.0, penetration / 0.001)
    contact = ratio^2 * (3 - 2 * ratio) * max(0, 1e6 * penetration + 150 * velocity)
    return (870 * 1e-4 * velocity, direction * (pressure_load + contact),
        direction * position, -870 * 7e-5 * velocity)
end

@testset "502d 단동·복동 회전 작동기 (IL)" begin
    for name in ("Single", "Double"), id in 1:4
        @testset "$name $id" begin
            result = run_case(rotary_case(name, id))
            file = "simscape_lib_fluid_systems_rotary_actuator_$(name)_$id.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))[2:end]
            expected = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows))
            signals = ("mdot_A", "torque", "angle", "mdot_B")
            outputs = name == "Single" ? 3 : 4
            @test size(expected) == (outputs + 1, 101)
            @test size(result.outputs["net"]) == (outputs, 101)
            @test maximum(abs, result.t - expected[1, :]) <= 1e-12
            if id == 3
                @test maximum(result.outputs["net"][3, :]) > 5
                @test maximum(result.outputs["net"][2, :]) > 1000
            end
            for k in 1:outputs
                reference = expected[1 + k, :]
                difference = result.outputs["net"][k, :] - reference
                error_ratio = maximum(abs, difference) / maximum(abs, reference)
                println("ROTARY_ACTUATOR $name $id $(signals[k]) simscape=$error_ratio")
                flush(stdout)
                # 접촉 시 각도 적분 오차는 강성 1e6 N·m/rad에 비례해 토크에 증폭된다.
                tolerance = id == 3 && k == 2 ? 1e-6 : 1e-8
                @test error_ratio <= tolerance
                if id <= 3
                    exact = [exact_rotary_state(name, id, t)[k] for t in result.t]
                    exact_error = maximum(abs, result.outputs["net"][k, :] - exact) / maximum(abs, exact)
                    @test exact_error <= tolerance
                end
            end
        end
    end
end

end
