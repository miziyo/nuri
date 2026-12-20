# 503d 원심 펌프의 기준 회로. 압력은 절대압력과 양정을 별도로 검사한다.
module CentrifugalBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function pump_case(domain, k)
    file = "centrifugal_pump_$(lowercase(domain)).toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = Dict(part["name"] => part for part in blocks["net"]["component"])
    pump = parts["pump"]
    speed = blocks["speed"]
    flow = blocks["flow"]
    if k == 2
        flow["value"] = 0.0
    elseif k == 3
        flow["value"] = 0.95
    elseif k == 4
        flow["value"] = 1.5
    elseif k == 5
        flow["value"] = -0.08
    elseif k == 6
        flow["value"] = 0.0
        speed["value"] = 0.0
    elseif k == 7
        flow["value"] = 0.025
        speed["value"] = -120.0
    elseif k == 8
        pump["diameter_ratio"] = 1.15
        pump["capacity_ref_nominal"] = 52e-3 / 60
        pump["capacity_ref_max"] = 93e-3 / 60
        pump["head_ref_max"] = 75.0
        pump["head_ref_nominal"] = 54.0
        pump["power_ref_nominal"] = 1300.0
        pump["omega_ref_analytic"] = 1520π / 30
        flow["value"] = 0.97
        speed["value"] = 165.0
        if domain == "TL"
            for name in ("inlet", "return", "source", "pump")
                parts[name]["area"] = 5e-4
            end
            parts["inlet"]["reservoir_temperature"] = 349.0
            parts["return"]["reservoir_temperature"] = 349.0
        end
    elseif k == 9
        speed["value"] = -195.0
        pump["mech_orientation"] = "negative"
        pump["diameter_ratio"] = 0.88
        pump["omega_threshold_factor"] = 0.02
    elseif k == 10
        speed["value"] = 200.0
        delete!(flow, "value")
        flow["type"] = "sine_wave"
        flow["bias"] = 0.73
        flow["amplitude"] = 0.65
        flow["frequency_SI"] = 1.0
        flow["phase"] = 0.0
    elseif k == 11
        flow["value"] = 0.007
        speed["value"] = 2.5
    elseif k >= 12
        # 유량 원천을 저항으로 바꾸고 회로의 유일한 신호 입력을 축 속도에 연결한다.
        load = parts["source"]
        load["type"] = "flow_resistance_$(lowercase(domain))"
        load["delta_p_nominal"] = 3e5
        load["mdot_nominal"] = 0.6
        load["laminar_fraction"] = 1e-3
        deleteat!(case.params["block"], 1)
        deleteat!(case.params["connection"], 1)
        case.params["connection"][1]["to"] = "net:1"
        if k == 13
            delete!(speed, "value")
            speed["type"] = "sine_wave"
            speed["bias"] = 185.0
            speed["amplitude"] = 22.0
            speed["frequency_SI"] = 1.0
            speed["phase"] = 0.0
        end
    end
    return case
end

@testset "503d 원심 펌프" begin
    for domain in ("IL", "TL"), k in 1:13
        @testset "$domain $k" begin
            tl = domain == "TL"
            result = run_case(pump_case(domain, k))
            outputs = result.outputs["net"]
            file = "simscape_lib_fluid_systems_centrifugal_$(domain)_$(lpad(k, 2, '0')).csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))
            signals = split(rows[1], ',')[2:end]
            reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
            count = tl ? 7 : 3
            @test size(reference) == (count + 1, 101)
            @test size(outputs) == (count, 101)
            @test maximum(abs, result.t - reference[1, :]) < 1e-12
            for (i, signal) in enumerate(signals)
                expected = reference[i+1, :]
                scale = maximum(abs, expected)
                error = maximum(abs, outputs[i, :] - expected)
                if scale < 1e-10
                    @test maximum(abs, outputs[i, :]) < 1e-10
                    continue
                end
                ratio = error / scale
                println("CENTRIFUGAL $domain $k $signal simscape=$ratio")
                @test ratio < 1e-7
            end
            index = tl ? 5 : 2
            rise = outputs[index, :] .- 3e6
            expected_rise = reference[index+1, :] .- 3e6
            delta = maximum(abs, rise - expected_rise)
            ratio = delta / maximum(abs, expected_rise)
            println("CENTRIFUGAL $domain $k pressure_rise_Pa simscape=$ratio")
            @test ratio < 1e-7
            if tl
                @test maximum(abs, outputs[1, :] + outputs[3, :]) < 1e-12
            end
            if k == 4
                @test maximum(rise) < 0
            elseif k == 5
                @test maximum(outputs[1, :]) < 0
                @test minimum(rise) > 0
            elseif k == 6
                @test maximum(abs, outputs[end, :]) < 1e-12
                @test minimum(rise) > 0
            elseif k == 9
                @test maximum(outputs[end, :]) < 0
                @test minimum(rise) > 0
            elseif k == 10
                @test rise[26] < rise[1] < rise[76]
            elseif k >= 12
                flow = outputs[1, :]
                @test minimum(flow) > 0
                loss = 3e5 / 0.6^2 .* flow .* sqrt.(flow.^2 .+ 0.0006^2)
                @test maximum(abs, rise - loss) < 1e-5
                if k == 13
                    @test flow[26] > flow[1] > flow[76]
                end
            end
        end
        flush(stdout)
    end
end

end
