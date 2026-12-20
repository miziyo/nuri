# 503f 기본 물 표를 쓰는 2상 유체 펌프. R2026a 회로의 SI 출력과 압력차를 대조한다.
module TwoPhaseCentrifugalBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function pump_case(k)
    file = "centrifugal_pump_2p.toml"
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
        set_geometry!(parts, 5e-4, 349.0)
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
    elseif k >= 14
        bias = (0.0, 0.0005, -0.0005, 0.04, -0.04, 0.0)
        amplitude = (0.02, 0.00045, 0.00045, 0.039, 0.039, 0.02)
        delete!(flow, "value")
        flow["type"] = "sine_wave"
        flow["bias"] = bias[k-13]
        flow["amplitude"] = amplitude[k-13]
        flow["frequency_SI"] = 1.0
        flow["phase"] = 0.0
        if k == 19
            set_geometry!(parts, 0.002, 348.0)
        end
    elseif k >= 12
        # 유량 원천을 저항으로 바꾸고 회로의 유일한 신호 입력을 축 속도에 연결한다.
        load = parts["source"]
        delete!(load, "power_spec")
        load["type"] = "flow_resistance_2p"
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

function set_geometry!(parts, area, temperature)
    for key in ("inlet", "return")
        parts[key]["area_A"] = area
        parts[key]["reservoir_temperature"] = temperature
    end
    parts["source"]["area_A"] = area
    parts["source"]["area_B"] = area
    parts["pump"]["area"] = area
end

function compare(k, solver)
    case = pump_case(k)
    case.params["block"][end]["linear_solver"] = solver
    result = run_case(case)
    outputs = result.outputs["net"]
    file = "simscape_lib_fluid_systems_centrifugal_2p_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    signals = split(rows[1], ',')[2:end]
    reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(reference) == (11, 101)
    @test size(outputs) == (10, 101)
    @test maximum(abs, result.t - reference[1, :]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = reference[i+1, :]
        scale = maximum(abs, expected)
        error = maximum(abs, outputs[i, :] - expected)
        if scale < 1e-10
            @test error < 1e-10
        else
            ratio = error / scale
            println("CENTRIFUGAL_2P $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    rise = outputs[5, :] .- 3e6
    expected_rise = reference[6, :] .- 3e6
    ratio = maximum(abs, rise - expected_rise) / maximum(abs, expected_rise)
    println("CENTRIFUGAL_2P $solver $k rise_Pa simscape=$ratio")
    @test ratio < 1e-7
    @test maximum(abs, outputs[1, :] + outputs[3, :]) < 1e-12
    # 두 포트의 에너지 유량 차이로 얻은 유체 동력도 따로 비교한다.
    power = -outputs[2, :] - outputs[4, :]
    reference_power = -reference[3, :] - reference[5, :]
    @test maximum(abs, power - reference_power) < max(1e-8, 1e-7 * maximum(abs, reference_power))
    if k == 2 || k == 6
        @test maximum(abs, power) < 1e-9
        @test minimum(rise) > 0
    elseif k == 4 || k == 5
        @test maximum(power) < 0
    elseif k == 12 || k == 13
        flow = outputs[1, :]
        loss = 3e5 / 0.6^2 .* flow .* sqrt.(flow.^2 .+ 0.0006^2)
        @test maximum(abs, rise - loss) < 1e-5
        if k == 13
            @test flow[26] > flow[1] > flow[76]
        end
    elseif k == 14 || k == 19
        @test minimum(power) < 0 < maximum(power)
        @test minimum(outputs[1, :]) < 0 < maximum(outputs[1, :])
    end
end

@testset "503f 2상 유체 원심 펌프" begin
    for solver in ("dense", "sparse"), k in 1:19
        @testset "$solver $k" begin
            compare(k, solver)
        end
        flush(stdout)
    end
end

end
