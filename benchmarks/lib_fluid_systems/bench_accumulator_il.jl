# 504a Simscape Fluids R2026a의 충전·방전·접촉과 독립 질량 보존 해를 비교한다.
module AccumulatorILBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function accumulator_case(name, id)
    gas = name == "Gas"
    file = gas ? "gas_charged_accumulator_il.toml" : "spring_loaded_accumulator_il.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = Dict(part["name"] => part for part in blocks["net"]["component"])
    flow = blocks["flow"]
    storage = parts["storage"]
    storage["dynamic_compressibility"] = id ∉ (2, 7, 8)
    if id == 3
        storage["liquid_volume"] = 0.003
        parts["oil"]["beta_L_atm"] = 3e8
        flow["amplitude"] = -0.35
        flow["bias"] = 0.03
        if gas
            storage["p_precharge"] = 1.5e6
            storage["k_sh"] = 1.25
        else
            storage["p_preload"] = 1.5e6
            storage["p_max"] = 4.4e6
        end
    elseif id in (4, 7)
        storage["liquid_volume"] = 1e-5
        flow["amplitude"] = -0.04
    elseif id in (5, 8)
        storage["capacity"] = 0.004
        storage["liquid_volume"] = gas ? 0.00099 : 0.00399
        if gas
            storage["dead_volume"] = 0.003
        end
        flow["amplitude"] = 0.08
    elseif id == 6
        storage["liquid_volume"] = 0.001
        flow["amplitude"] = 0.25
        flow["bias"] = -0.12
        if gas
            storage["k_sh"] = 1.0
        end
    elseif id == 9
        parts["oil"]["air_fraction"] = 0.005
        flow["amplitude"] = 0.42
    elseif id == 10
        storage["liquid_volume"] = 0.001
        flow["amplitude"] = 250000.0
        flow["bias"] = 1700000.0
        parts["inlet"]["pressure_input"] = true
        parts["source"]["type"] = "flow_resistance_il"
        parts["source"]["delta_p_nominal"] = 2e5
        parts["source"]["mdot_nominal"] = 0.25
        parts["source"]["laminar_fraction"] = 0.2
    end
    return case, flow, storage
end

# 2·7·8번은 일정 밀도이므로 원천의 정현파를 적분해 직접 체적을 구할 수 있다.
function prescribed_pressure(storage, flow, time, gas)
    mass = flow["amplitude"] * (1 - cospi(2 * time)) / (2π)
    volume = storage["liquid_volume"] + mass / (870 * exp((1e6 - 101325) / 1.5e9))
    capacity = storage["capacity"]
    if gas
        pressure = 1e6 * (capacity / (capacity - volume))^1.4
        limit = capacity - storage["dead_volume"]
    else
        pressure = 1e6 + 2e6 * volume / capacity
        limit = capacity
    end
    return pressure + 1e10 * (volume - clamp(volume, 0.0, limit))
end

@testset "504a 등온 액체 축압기" begin
    for name in ("Gas", "Spring"), id in 1:10
        @testset "$name $id" begin
            case, flow, storage = accumulator_case(name, id)
            result = run_case(case)
            outputs = result.outputs["net"]
            file = "simscape_lib_fluid_systems_accumulator_il_$(name)_$id.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))
            reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
            @test size(reference) == (3, 101)
            @test size(outputs) == (2, 101)
            @test maximum(abs, result.t - reference[1, :]) < 1e-12
            # 압력과 유량 각각에서 101시점 최대 절대 오차를 신호 최대 절댓값으로 나눈다.
            for (i, label) in enumerate(("mdot_kg_s", "pressure_Pa"))
                expected = reference[i+1, :]
                ratio = maximum(abs, outputs[i, :] - expected) / maximum(abs, expected)
                println("ACCUMULATOR_IL $name $id $label simscape=$ratio")
                @test ratio < 1e-7
            end
            pressure = outputs[2, :]
            @test minimum(pressure) > 0
            if id in (2, 7, 8)
                exact = [prescribed_pressure(storage, flow, time, name == "Gas") for time in result.t]
                @test maximum(abs, pressure - exact) / maximum(abs, exact) < 1e-9
            end
            if id in (4, 7)
                @test minimum(pressure) < 1e6
            elseif id in (5, 8)
                full = name == "Gas" ? 1e6 * (4 / 3)^1.4 : 3e6
                @test maximum(pressure) > full
            elseif id == 10
                @test pressure[end] > pressure[1]
                @test maximum(outputs[1, :]) - minimum(outputs[1, :]) > 0.1
            end
        end
        flush(stdout)
    end
end

end
