# 503e 제트 펌프. MATLAB R2026a의 동명 회로에서 얻은 SI 출력과 압력차를 대조한다.
module JetPumpBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function jet_case(domain, k)
    file = "jet_pump_$(lowercase(domain)).toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = Dict(part["name"] => part for part in blocks["net"]["component"])
    pump = parts["pump"]
    drive = blocks["drive"]
    flow = (1.0, 0.4)
    temperatures = (314.0, 314.0, 314.0)
    if k == 2
        flow = (1.7, 1.2)
        temperatures = (327.0, 297.0, 311.0)
    elseif k == 3
        flow = (1.0, 0.0)
    elseif k == 4
        flow = (1.2, -0.4)
        temperatures = (351.0, 311.0, 298.0)
    elseif k == 5
        flow = (-0.3, 1.5)
        temperatures = (311.0, 330.0, 287.0)
    elseif k == 6
        flow = (-1.0, -0.6)
        temperatures = (311.0, 335.0, 304.0)
    elseif k == 7
        flow = (0.4, 0.12)
        pump["nozzle_area"] = 6e-5
        pump["area_ratio_nozzle_throat"] = 0.35
        pump["area_ratio_diffuser"] = 0.41
        pump["loss_coeff_nozzle"] = 0.15
        pump["loss_coeff_secondary"] = 0.012
        pump["loss_coeff_throat"] = 0.08
        pump["loss_coeff_diffuser"] = 0.18
    elseif k == 8
        flow = (1.4, 0.5)
        pump["p_nozzle_min"] = 2999500.0
    elseif k == 9
        flow = (0.002, 0.003)
    elseif k == 10
        temperatures = (350.0, 290.0, 313.0)
    elseif k == 11
        flow = (0.0, 0.0)
    elseif k == 12
        flow = (0.4, -0.9)
    elseif k == 13
        flow = (-0.6, 0.25)
    elseif k == 14
        flow = (0.0, 1.1)
        temperatures = (295.0, 328.0, 314.0)
    elseif k == 15
        flow = (0.44, -0.44)
        temperatures = (325.0, 302.0, 296.0)
    elseif k == 16
        flow = (0.0, 0.0)
        temperatures = (349.0, 298.0, 317.0)
    elseif k >= 17
        temperatures = (319.0, 307.0, 301.0)
        resistance = parts["secondary"]
        resistance["type"] = "flow_resistance_$(lowercase(domain))"
        resistance["delta_p_nominal"] = 20000.0
        resistance["mdot_nominal"] = 0.4
        resistance["laminar_fraction"] = 0.001
        deleteat!(case.params["block"], 2)
        deleteat!(case.params["connection"], 2)
    end
    if domain == "TL"
        for i in 1:3
            parts["reservoir$(i-1)"]["reservoir_temperature"] = temperatures[i]
        end
    end
    drive["value"], blocks["draw"]["value"] = flow
    if k == 10 || k == 18
        delete!(drive, "value")
        drive["type"] = "sine_wave"
        drive["bias"] = 1.25
        drive["amplitude"] = 0.75
        drive["frequency_SI"] = 1.0
        drive["phase"] = 0.0
    end
    return case
end

function compare(domain, k)
    case = jet_case(domain, k)
    case.params["block"][end]["linear_solver"] = "dense"
    result = run_case(case)
    case.params["block"][end]["linear_solver"] = "sparse"
    sparse = run_case(case)
    @test sparse.t == result.t
    @test all(isapprox.(sparse.outputs["net"], result.outputs["net"]; atol=1e-8, rtol=1e-9))
    outputs = result.outputs["net"]
    file = "simscape_lib_fluid_systems_jet_pumps_$(domain)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    signals = split(rows[1], ',')[2:end]
    reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    tl = domain == "TL"
    count = tl ? 11 : 3
    @test size(reference) == (count + 1, 101)
    @test size(outputs) == (count, 101)
    @test maximum(abs, result.t - reference[1, :]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = reference[i+1, :]
        scale = maximum(abs, expected)
        error = maximum(abs, outputs[i, :] - expected)
        # 기준값이 영인 열과 극소 열전도량은 절대 오차도 함께 본다.
        if scale < 1e-10
            @test error < 1e-10
        else
            ratio = error / scale
            println("JET $domain $k $signal simscape=$ratio absolute=$error")
            @test ratio < 1e-7
        end
        if i <= 2
            difference = maximum(abs, expected .- 3e6)
            @test error < max(1e-8, 1e-7 * difference)
        end
    end
    if tl
        @test maximum(abs, outputs[3, :] + outputs[5, :] + outputs[7, :]) < 1e-12
        @test maximum(abs, outputs[4, :] + outputs[6, :] + outputs[8, :]) < 1e-8
        if k == 16
            @test outputs[4, 1] > 0 > outputs[6, 1]
            @test outputs[9, 1] > outputs[11, 1] > outputs[10, 1]
        end
    end
    if k == 1
        @test minimum(outputs[1, :]) > 3e6 > maximum(outputs[2, :])
    elseif k == 8
        @test minimum(outputs[2, :]) > 3e6
    elseif k >= 17
        # 저장조에서 펌프로 흡입된 유량을 압력 손실식과도 대조한다.
        drive = k == 17 ? ones(101) : 1.25 .+ 0.75 .* sin.(2π .* result.t)
        suction = tl ? outputs[5, :] : -outputs[3, :] - drive
        @test minimum(suction) > 0
        drop = 20000 / 0.4^2 .* suction .* sqrt.(suction.^2 .+ 0.0004^2)
        @test maximum(abs, 3e6 .- outputs[2, :] - drop) < 1e-5
        if k == 18
            @test suction[26] > suction[1] > suction[76]
        end
    end
end

@testset "503e 제트 펌프" begin
    for domain in ("IL", "TL"), k in 1:18
        @testset "$domain $k" begin
            compare(domain, k)
        end
        flush(stdout)
    end
end

end
