# 506a 터빈. 세 유체의 53개 조건을 두 솔버에서 101시점씩 비교한다.
module TurbineBenchmark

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

function turbine_case(domain, k)
    name = "turbine_" * lowercase(domain) * ".toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = Dict(part["name"] => part for part in blocks["net"]["component"])
    turbine = parts["machine"]
    speed = blocks["speed"]
    ratios = (2, 1.1, 1.2, 1.3, 1.5, 1.8, 1.95, 2.1, 2.5, 3, 4, 1.01, 1.001, 1.0001, 1, 0.99, 0.8, 0.5, 1.4, 2.8)
    ratio = k <= length(ratios) ? ratios[k] : 2
    base = 101325.0
    temperature = (540.0, 460.0)
    humidity = (0.008, 0.008)
    area = domain == "2P" ? (0.01, 0.01) : (1.0, 1.0)
    nominal = domain == "2P" ? 0.48 : 48.0
    if k == 19 || k == 20
        turbine["pr_nom"] = 3.0
        turbine["mdot_nom"] = nominal / 2
        turbine["efficiency_constant"] = 0.68
        turbine["mechanical_efficiency"] = 0.82
    elseif 21 <= k <= 26
        speed["value"] = (500.0, 20.0, 1.0, 0.1, -80.0, 0.0)[k-20]
    elseif k == 27
        temperature = (430.0, 400.0)
        humidity = (0.018, 0.004)
        ratio = 1.7
    elseif k == 28
        base = 1.6e5
        ratio = 1.6
        temperature = (574.0, 421.0)
        humidity = (0.004, 0.012)
    elseif k == 29
        turbine["mdot_nom"] = nominal / 3
        turbine["p_reference"] = 130000.0
        turbine["T_reference"] = 355.0
        area = area .* (0.35, 0.5)
    elseif k == 30
        area = area .* (0.75, 1.8)
        ratio = 1.4
    elseif k == 31
        area = area .* (1.8, 0.75)
        ratio = 1.7
    elseif k == 32
        turbine["mechanical_efficiency"] = 0.99
        turbine["efficiency_constant"] = 0.9
        ratio = 2.5
    elseif 33 <= k <= 48
        ratio = (1, 1.02, 1.1, 1.25, 1.3, 1.4, 1.55, 1.75, 2, 2.15, 2.3, 2.4, 2.7, 4, 0.8, 0.97)[k-32]
        turbine["pr_mdot_TLU"] = [1.25, 1.5, 1.8, 2.1, 2.3]
        turbine["mdot_TLU"] = nominal .* [0.6, 0.75, 0.85, 0.98, 1.0]
        turbine["pr_eta_TLU"] = [1.1, 1.3, 1.55, 1.75, 2.1, 2.4]
        turbine["eta_TLU"] = [0.52, 0.62, 0.75, 0.88, 0.9, 0.73]
    elseif 49 <= k <= 52
        turbine["variable_nozzle"] = true
        turbine["min_nozzle_opening"] = 0.1
        turbine["max_nozzle_opening"] = 0.85
        opening = Dict{String,Any}("name" => "opening", "type" => "constant", "value" => 1.0)
        if k == 52
            sine_input!(opening, 0.49, 0.45)
        else
            opening["value"] = (0.04, 0.55, 0.95)[k-48]
        end
        insert!(case.params["block"], 2, opening)
        push!(case.params["connection"], Dict("from" => "opening:1", "to" => "net:2"))
    elseif k == 53
        sine_input!(speed, 530.0, 800.0)
    end
    if k in (16, 17, 18, 25, 26, 47, 48)
        turbine["model"] = "simscape_r2026a"
    end
    turbine["area_A"], turbine["area_B"] = area
    for (i, tag) in enumerate(("supply", "sink"))
        reservoir = parts[tag]
        reservoir["reservoir_pressure"] = i == 1 ? ratio * base : base
        reservoir["reservoir_temperature"] = temperature[i]
        reservoir["area_A"] = area[i]
        if domain == "MA"
            reservoir["humidity"] = humidity[i]
        end
    end
    return case
end

function compare(domain, k, solver)
    case = turbine_case(domain, k)
    case.params["block"][end]["linear_solver"] = solver
    result = run_case(case)
    outputs = result.outputs["net"]
    if domain == "MA"
        outputs = outputs[[1, 2, 4, 5, 7, 8, 9, 3, 6], :]
        @test maximum(abs, outputs[8, :] + outputs[9, :]) < 1e-12
    end
    file = "simscape_lib_fluid_systems_turbines_$(domain)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    count = domain == "MA" ? 9 : 7
    @test size(reference) == (count + 1, 101)
    @test size(outputs) == (count, 101)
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
            println("TURBINE $domain $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    power = outputs[2, :] + outputs[4, :]
    expected_power = reference[3, :] + reference[5, :]
    @test maximum(abs, power - expected_power) < max(1e-7, 1e-7 * maximum(abs, expected_power))
    if k in (16, 17, 18, 47, 48)
        @test maximum(outputs[1, :]) < 0
    elseif k in (15, 33)
        @test maximum(abs, outputs[5, :]) < 1e-10
    elseif k == 52
        @test maximum(outputs[1, :]) > 8 * minimum(outputs[1, :])
    elseif k == 53
        @test minimum(outputs[5, :]) < 4 * maximum(outputs[5, :]) < 0
    else
        @test minimum(power) > 0
    end
end

@testset "506a 기체·습공기·2상 유체 터빈" begin
    for solver in ("dense", "sparse"), domain in ("G", "MA", "2P"), k in 1:53
        @testset "$solver $domain $k" begin
            compare(domain, k, solver)
        end
        flush(stdout)
    end
end

end
