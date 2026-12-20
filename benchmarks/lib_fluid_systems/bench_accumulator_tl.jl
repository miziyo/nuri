# 504b 열액체 축압기. Simscape R2026a의 질량·에너지 유량, 압력, 경계와 저장액 온도.
module AccumulatorTLBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function accumulator_case(id)
    file = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "gas_charged_accumulator_tl.toml")
    case = load_case(file)
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = Dict(part["name"] => part for part in blocks["net"]["component"])
    flow = blocks["flow"]
    storage = parts["storage"]
    if id == 2
        flow["amplitude"] = -0.125
        parts["inlet"]["reservoir_temperature"] = 300.0
        storage["T_I"] = 348.0
        parts["heat"]["heat_flow"] = 1250.0
    elseif id == 3
        storage["liquid_volume"] = 0.003
        flow["amplitude"] = -0.35
        flow["bias"] = 0.03
        storage["p_precharge_gauge"] = 1.5e6
        storage["k_sh"] = 1.25
        parts["heat"]["heat_flow"] = -800.0
    elseif id == 4
        storage["liquid_volume"] = 0.0015
        flow["amplitude"] = 0.0
        parts["heat"]["heat_flow"] = 3500.0
    elseif id == 5 || id == 6
        storage["capacity"] = 0.004
        storage["liquid_volume"] = 0.00099
        storage["dead_volume"] = 0.003
        flow["amplitude"] = 0.08
        if id == 6
            storage["damping_coeff"] = 1e13
        end
    elseif id == 7
        storage["liquid_volume"] = 0.0008
        storage["k_sh"] = 1.0
        flow["amplitude"] = 0.35
        flow["bias"] = 0.12
        for name in ("inlet", "storage", "source")
            parts[name]["area"] = 0.0008
        end
    elseif id == 8
        storage["liquid_volume"] = 0.001
        flow["amplitude"] = 250000.0
        flow["bias"] = 1700000.0
        parts["inlet"]["pressure_input"] = true
        parts["source"]["type"] = "flow_resistance_tl"
        parts["source"]["delta_p_nominal"] = 2e5
        parts["source"]["mdot_nominal"] = 0.25
        parts["source"]["laminar_fraction"] = 0.2
    elseif id == 9
        storage["liquid_volume"] = 1.5e-5
        parts["inlet"]["reservoir_temperature"] = 310.0
        flow["amplitude"] = -0.04
    end
    return case
end

@testset "504b 열액체 축압기" begin
    peak = zeros(9)
    for id in 1:9
        @testset "TL $id" begin
            result = run_case(accumulator_case(id))
            outputs = result.outputs["net"]
            file = "simscape_lib_fluid_systems_accumulator_tl_$id.csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))
            signals = split(rows[1], ',')[2:end]
            reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
            @test size(reference) == (6, 101)
            @test size(outputs) == (5, 101)
            @test maximum(abs, result.t - reference[1, :]) <= 1e-12
            # 신호별 최대 정규화 오차는 1e-7, 유량을 끈 경우는 절대 오차 1e-12 kg/s다.
            for (i, signal) in enumerate(signals)
                expected = reference[i+1, :]
                error = maximum(abs, outputs[i, :] - expected)
                if id == 4 && i == 1
                    @test maximum(abs, expected) < 1e-12
                    @test error < 1e-12
                    continue
                end
                ratio = error / maximum(abs, expected)
                println("ACCUMULATOR_TL $id $signal simscape=$ratio")
                @test ratio < 1e-7
            end
            peak[id] = maximum(outputs[3, :])
            @test minimum(outputs[3, :]) > 0
            if id == 4
                @test outputs[5, end] > outputs[5, 1] + 0.5
                @test outputs[3, end] > outputs[3, 1]
                @test minimum(outputs[2, :]) > 0
            elseif id == 5 || id == 6
                @test peak[id] > 1001325 * (4 / 3)^1.4
            elseif id == 9
                @test 1001325 < minimum(outputs[3, :]) < 1002000
            end
        end
        flush(stdout)
    end
    # 압력은 상태다. 유량이 영이 된 후에도 강한 감쇠로 생긴 차이가 남는다.
    @test peak[6] > peak[5] + 10000
end

end
