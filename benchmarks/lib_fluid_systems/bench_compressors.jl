# 506c 압축기. 세 유체의 48개 조건을 두 솔버에서 101시점씩 비교한다.
module CompressorBenchmark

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
    name = "compressor_" * lowercase(domain) * ".toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = Dict(part["name"] => part for part in blocks["net"]["component"])
    compressor = parts["machine"]
    speed = blocks["speed"]
    tp = domain == "2P"
    area = tp ? (0.01, 0.01) : (1.0, 1.0)
    base = 101325.0
    temperature = tp ? (460.0, 520.0) : (294.0, 330.0)
    humidity = (0.004, 0.002)
    reference = tp ? 373.15 : 288.15
    flow = tp ? 0.2 : 33.0
    design = (tp ? 25000 : 10000) * π / 30
    normalized = 1.0
    if k <= 18
        p = (1, 0.02, 0.10, 0.25, 0.4, 0.5, 0.65, 0.75, 0.83, 0.9, 0.95, 1.02, 1.05, 1.08, 1.1, 1.13, 1.15, 1.18)
        ratio = 1 + 2 * p[k]
    elseif k <= 26
        normalized = (0.5, 0.65, 0.75, 0.8, 0.85, 0.9, 0.95, 1.025)[k-18]
        ratio = 1 + 2 * normalized^7.5
    elseif k <= 32
        compressor["efficiencyType"] = "constant"
        compressor["efficiencyValue"] = 0.75
        ratio = (1, 1.25, 2, 2.4, 3, 3.25)[k-26]
    elseif k == 33
        merge!(compressor, Dict("a" => 1.4, "b" => 3.0, "k" => 0.05, "c" => 2.5, "d" => 3.4, "cCap" => 6.0,
            "dCap" => 0.8, "etaMax" => 0.93, "etaMin" => 0.61, "mechanical_efficiency" => 0.72))
        ratio = 2.25
        normalized = 0.91
    elseif k == 34
        compressor["NDes"] = design * 0.75
        compressor["p_reference"] = 150000.0
        compressor["T_reference"] = 335.0
        normalized = 0.75 * sqrt(reference / 335)
        base = 155000.0
        area = area .* (0.7, 1.8)
        ratio = 2.7
    elseif k == 35
        area = area .* (2.0, 0.42)
        temperature = temperature .+ (25.0, 35.0)
        humidity = (0.013, 0.008)
        normalized = 0.92
        ratio = 2.0
        if domain == "MA"
            compressor["RH_reference"] = 0.55
        end
    else
        compressor["omega_TLU"] = design .* [0.65, 0.85, 1.0, 1.15]
        compressor["beta_TLU"] = [0.0, 0.2, 0.65, 1.0]
        compressor["pr_TLU"] = [[1.05, 1.15, 1.27, 1.38], [1.28, 1.43, 1.68, 1.9],
            [1.6, 1.9, 2.35, 2.7], [2.08, 2.4, 2.8, 3.2]]
        compressor["mdot_TLU"] = [flow .* row for row in ([0.62, 0.6, 0.57, 0.5], [0.9, 0.87, 0.8, 0.69],
            [1.0, 0.96, 0.89, 0.75], [1.12, 1.08, 0.97, 0.82])]
        compressor["eta_TLU"] = [[0.71, 0.75, 0.78, 0.7], [0.76, 0.81, 0.86, 0.78],
            [0.8, 0.84, 0.89, 0.79], [0.75, 0.8, 0.84, 0.78]]
        compressor["surge_line"] = "simscape_r2026a"
        normalized = (0.65, 0.75, 0.85, 0.9, 0.95, 1, 1, 1, 1.1, 1.10, 1, 0.85, 1)[k-35]
        ratio = (1.18, 1.46, 1.5, 1.88, 2, 1.7, 1.9, 2.29, 2.38, 2.55, 1.2, 1.25, 1.7)[k-35]
        if domain == "MA" && k == 36
            normalized = 0.68
        end
    end
    omega = normalized * design * sqrt(temperature[1] / reference)
    if k == 48
        sine_input!(speed, omega * 0.03, omega)
    else
        speed["value"] = omega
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
        outputs = outputs[[1, 2, 4, 5, 7, 8, 9, 3, 6, (10:size(outputs, 1))...], :]
        @test maximum(abs, outputs[8, :] + outputs[9, :]) < 1e-12
    end
    file = "simscape_lib_fluid_systems_compressors_$(domain)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    count = (domain == "MA" ? 9 : 7) + (k >= 36 ? 1 : 0)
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
            println("COMPRESSOR $domain $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    power = outputs[2, :] + outputs[4, :]
    expected_power = reference[3, :] + reference[5, :]
    @test maximum(abs, power - expected_power) < max(1e-7, 1e-7 * maximum(abs, expected_power))
    @test minimum(outputs[1, :]) > 0
    if k == 27
        @test maximum(abs, power) < 1e-7
    else
        @test maximum(power) < 0
    end
    eta = k == 33 ? 0.72 : 0.9
    speed = case.params["block"][1]
    omega = k == 48 ? speed["bias"] .+ speed["amplitude"] .* sin.(2π .* result.t) : speed["value"]
    @test maximum(abs, power .+ outputs[5, :] .* omega .* eta) < 1e-6
end

@testset "506c 기체·습공기·2상 유체 압축기" begin
    for solver in ("dense", "sparse"), domain in ("G", "MA", "2P"), k in 1:48
        @testset "$solver $domain $k" begin
            compare(domain, k, solver)
        end
        flush(stdout)
    end
end

end
