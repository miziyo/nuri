# 506b 용적식 압축기. 세 유체의 48개 조건을 두 솔버에서 101시점씩 비교한다.
module DisplacementCompressorBenchmark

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

function compressor_case(domain, k)
    name = "pd_compressor_" * lowercase(domain) * ".toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = Dict(part["name"] => part for part in blocks["net"]["component"])
    compressor = parts["machine"]
    speed = blocks["speed"]
    ratios = (2, 1, 1.05, 1.15, 1.5, 2.5, 3, 4, 5, 6, 8, 12, 0.95, 0.8, 0.5)
    ratio = k <= length(ratios) ? ratios[k] : 2
    base = 101325.0
    temperature = domain == "2P" ? (480.0, 520.0) : (312.0, 310.0)
    humidity = k in (10, 11, 12, 43, 47) ? (0.009, 0.002) : (0.009, 0.007)
    if k == 47 && domain == "MA"
        temperature = (285.0, 310.0)
        humidity = (0.003, 0.002)
    end
    area = (0.01, 0.01)
    if 16 <= k <= 24
        speed["value"] = (400.0, 20.0, 1.0, 0.1, 0.0, -0.1, -1.0, -50.0, -200.0)[k-15]
    elseif k == 25
        compressor["v_disp"] = 240e-6 / (2π)
        compressor["eta_vol_nom"] = 0.81
        compressor["pr_nom"] = 3.4
        compressor["n"] = 1.41
        compressor["mechanical_efficiency"] = 0.73
        ratio = 2.1
        area = (0.00045, 0.0008)
    elseif k == 26
        compressor["n"] = 1.01
        compressor["v_disp"] = 70e-6 / (2π)
        ratio = 3
    elseif k == 27
        base = 152000.0
        ratio = 1.7
        humidity = (0.016, 0.004)
        temperature = temperature .+ (35, 21)
    elseif k in (28, 29)
        compressor["dispSpec"] = "flow_speed"
        compressor["mdot_nom"] = 0.006
        compressor["omega_nom"] = 2150π / 30
        if k == 29
            ratio = 4
            temperature = temperature .+ (40, 0)
            if domain == "MA"
                compressor["p_in_nominal"] = 160000.0
                compressor["T_in_nominal"] = 350.0
                compressor["RH_in_nominal"] = 0.37
            else
                compressor["p_in_nom"] = 160000.0
                compressor["T_in_nom"] = temperature[1]
            end
        end
    elseif 30 <= k <= 39
        compressor["thermodynamicModelSpec"] = "isentropic"
        ratio = (1.1, 1.25, 1.5, 1.9, 2, 3, 4, 5, 0.7, 2.15)[k-29]
        if k == 39
            compressor["v_disp"] = 190e-6 / (2π)
            compressor["eta_vol_nom"] = 0.87
            compressor["eta_isen"] = 0.81
            compressor["pr_nom"] = 3.2
            area = (0.0004, 0.00028)
        end
    elseif 40 <= k <= 47
        compressor["pr_TLU"] = [1.25, 2.0, 3.5, 5.0]
        compressor["omega_TLU"] = [500, 1400, 2000, 3200] .* (π / 30)
        compressor["eta_vol_TLU"] = [[0.94, 0.92, 0.91, 0.86], [0.90, 0.87, 0.86, 0.82],
            [0.86, 0.84, 0.81, 0.77], [0.76, 0.73, 0.71, 0.66]]
        compressor["eta_isen_TLU"] = [[0.91, 0.89, 0.88, 0.82], [0.84, 0.8, 0.78, 0.75],
            [0.76, 0.74, 0.71, 0.67], [0.68, 0.65, 0.63, 0.60]]
        j = mod(k - 40, 4) + 1
        ratio = (1.15, 2.5, 3.5, 5.7)[j]
        speed["value"] = (400, 1600, 2000, 4150)[j] * π / 30
        if k >= 44
            compressor["thermodynamicModelSpec"] = "isentropic"
        end
    elseif k == 48
        sine_input!(speed, 180.0, 225.0)
    end
    if k in (13, 14, 15, 21, 22, 23, 24, 38)
        compressor["model"] = "simscape_r2026a"
    end
    compressor["area_A"], compressor["area_B"] = area
    for (i, tag) in enumerate(("supply", "sink"))
        reservoir = parts[tag]
        reservoir["reservoir_pressure"] = i == 2 ? ratio * base : base
        reservoir["reservoir_temperature"] = temperature[i]
        reservoir["area_A"] = area[i]
        if domain == "MA"
            reservoir["humidity"] = humidity[i]
        end
    end
    return case
end

function compare(domain, k, solver)
    case = compressor_case(domain, k)
    case.params["block"][end]["linear_solver"] = solver
    result = run_case(case)
    outputs = result.outputs["net"]
    if domain == "MA"
        outputs = outputs[[1, 2, 4, 5, 7, 8, 9, 3, 6], :]
        @test maximum(abs, outputs[8, :] + outputs[9, :]) < 1e-12
    end
    file = "simscape_lib_fluid_systems_pd_compressors_$(domain)_$(lpad(k, 2, '0')).csv"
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
            println("PD_COMPRESSOR $domain $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    power = outputs[2, :] + outputs[4, :]
    expected_power = reference[3, :] + reference[5, :]
    @test maximum(abs, power - expected_power) < max(1e-7, 1e-7 * maximum(abs, expected_power))
    if 21 <= k <= 24
        @test maximum(outputs[1, :]) < 0
    elseif k == 2
        @test maximum(abs, outputs[5, :]) < 1e-10
    elseif k == 20
        @test maximum(abs, outputs[1, :]) < 1e-10
        @test minimum(outputs[5, :]) > 0
    elseif k in (13, 14, 15, 38)
        @test maximum(outputs[5, :]) < 0
    elseif k == 48
        @test maximum(outputs[1, :]) > 5 * minimum(outputs[1, :])
    else
        @test maximum(power) < 0
    end
    if 30 <= k <= 39 || 44 <= k <= 47
        speed = case.params["block"][1]["value"]
        @test maximum(abs, power + outputs[5, :] * (speed * 0.9)) < 1e-7
    end
end

@testset "506b 기체·습공기·2상 유체 용적식 압축기" begin
    for solver in ("dense", "sparse"), domain in ("G", "MA", "2P"), k in 1:48
        @testset "$solver $domain $k" begin
            compare(domain, k, solver)
        end
        flush(stdout)
    end
end

end
