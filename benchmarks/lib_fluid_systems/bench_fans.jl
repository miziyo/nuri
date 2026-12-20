# 503h 기체와 습공기 팬을 정압 상승, 질량·에너지·축의 부호까지 Simscape와 대조한다.
module FanBenchmark

using NuriCore: load_case, run_case
using Test
using NuriNetwork
using NuriSystem

function sine_input!(block, amplitude, bias)
    delete!(block, "value")
    block["type"] = "sine_wave"
    block["amplitude"] = amplitude
    block["bias"] = bias
    block["frequency_SI"] = 1.0
    block["phase"] = 0.0
    return nothing
end

function fan_case(domain, k)
    name = "fan_" * lowercase(domain) * ".toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = Dict(part["name"] => part for part in blocks["net"]["component"])
    fan = parts["machine"]
    speed = blocks["speed"]
    flow = blocks["flow"]
    pressure = 120000.0
    temperature = (303.0, 303.0)
    humidity = (0.01, 0.01)
    if k == 2
        flow["value"] = 0.0
    elseif k == 3
        flow["value"] = 0.22
    elseif k == 4
        flow["value"] = 0.36
    elseif k == 5
        flow["value"] = -0.05
        temperature = (321.0, 310.0)
        humidity = (0.014, 0.006)
    elseif k == 6
        flow["value"] = 0.0
        speed["value"] = 0.0
    elseif k == 7
        flow["value"] = 0.008
        speed["value"] = -100.0
    elseif k == 8
        flow["value"] = 0.102
        speed["value"] = 233.0
        temperature = (342.0, 331.0)
        humidity = (0.024, 0.014)
        pressure = 170000.0
        fan["area_A"] = 0.004
        parts["supply"]["area_A"] = 0.004
        fan["area_B"] = 0.007
        parts["sink"]["area_A"] = 0.007
        parts["load"]["area_A"] = 0.007
        parts["load"]["area_B"] = 0.007
        fan["diameter_ratio"] = 1.08
        fan["flow_rate_nominal"] = 0.15
        fan["pressure_nominal"] = 3900.0
        fan["eta_nominal"] = 0.61
        fan["pressure_max"] = 5700.0
        fan["flow_rate_max"] = 0.31
        fan["omega_ref_nominal"] = 2450π / 30
    elseif k == 9
        speed["value"] = -320.0
        fan["mech_orientation"] = "negative"
        fan["diameter_ratio"] = 0.9
    elseif k == 10
        speed["value"] = 325.0
        sine_input!(flow, 0.14, 0.155)
    elseif k == 11
        pressure = 240000.0
        temperature = (341.0, 323.0)
    elseif k == 12
        flow["value"] = 0.002
        speed["value"] = 3.14
    elseif k == 13 || k == 14
        deleteat!(case.params["block"], 1)
        deleteat!(case.params["connection"], 1)
        only(case.params["connection"])["to"] = "net:1"
        load = parts["load"]
        load["type"] = "flow_resistance_" * lowercase(domain)
        delete!(load, "power_spec")
        delete!(load, "area_A")
        delete!(load, "area_B")
        load["delta_p_nominal"] = 5000.0
        load["mdot_nominal"] = 0.12
        load["laminar_fraction"] = 0.05
        load["area"] = 0.01
        if k == 14
            sine_input!(speed, 30.0, 300.0)
        end
    elseif k == 15
        speed["value"] = 340.0
        flow["value"] = 0.185
        fan["mechanical_power_spec"] = "power"
        fan["power_nominal"] = 2250.0
    elseif k == 16
        temperature = (328.0, 300.0)
        humidity = (0.015, 0.006)
        sine_input!(flow, 0.08, 0.0)
    elseif k == 17
        temperature = (313.0, 331.0)
        humidity = (0.006, 0.016)
        flow["value"] = -1e-6
    elseif k == 18
        sine_input!(speed, 325.0, 0.0)
    end
    for (i, reservoir) in enumerate((parts["supply"], parts["sink"]))
        reservoir["reservoir_pressure"] = pressure
        reservoir["reservoir_temperature"] = temperature[i]
        if domain == "MA"
            reservoir["humidity"] = humidity[i]
        end
    end
    return case, pressure
end

function compare(domain, k, solver)
    case, inlet = fan_case(domain, k)
    case.params["block"][end]["linear_solver"] = solver
    result = run_case(case)
    outputs = result.outputs["net"]
    file = "simscape_lib_fluid_systems_fans_$(domain)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(reference) == (9, 101)
    @test size(outputs) == (8, 101)
    @test maximum(abs, result.t - reference[1, :]) < 1e-12
    @test maximum(abs, outputs[1, :] + outputs[3, :]) < 1e-12
    for (i, signal) in enumerate(split(rows[1], ',')[2:end])
        expected = reference[i+1, :]
        error = maximum(abs, outputs[i, :] - expected)
        scale = maximum(abs, expected)
        if scale < 1e-10
            @test error < 1e-10
        else
            ratio = error / scale
            println("FAN $domain $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    rise = outputs[5, :] .- inlet
    power = -(outputs[2, :] + outputs[4, :])
    expected = reference[6, :] .- inlet
    expected_power = -(reference[3, :] + reference[5, :])
    @test maximum(abs, rise - expected) < max(1e-8, 1e-7 * maximum(abs, expected))
    @test maximum(abs, power - expected_power) < max(1e-8, 1e-7 * maximum(abs, expected_power))
    if k == 5 || k == 17
        @test maximum(power) < 0
    elseif k == 6
        @test maximum(abs, outputs[8, :]) < 1e-10
    elseif k == 13 || k == 14
        @test minimum(outputs[1, :]) > 0
    elseif k == 16
        @test minimum(outputs[1, :]) < 0 < maximum(outputs[1, :])
        @test minimum(power) < 0 < maximum(power)
    elseif k == 18
        @test minimum(outputs[8, :]) < 0 < maximum(outputs[8, :])
    end
end

@testset "503h 기체·습공기 팬" begin
    for solver in ("dense", "sparse"), domain in ("G", "MA"), k in 1:18
        @testset "$solver $domain $k" begin
            compare(domain, k, solver)
        end
        flush(stdout)
    end
end

end
