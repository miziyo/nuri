# 506d 이젝터. 두 유체의 32개 조건을 두 솔버에서 101시점씩 비교한다.
module EjectorBenchmark

using NuriCore: load_case, run_case
using Test
using NuriNetwork
using NuriSystem

function ejector_case(domain, k)
    name = "ejector_" * lowercase(domain) * ".toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = Dict(part["name"] => part for part in blocks["net"]["component"])
    ejector = parts["machine"]
    area = (0.01, 0.01, 0.01)
    temperature = (340.0, 318.0, 310.0)
    pressure = (6e5, 1.1e5, 1e5)
    humidity = (0.004, 0.003, 0.011)
    if k <= 12
        discharge = (1.1, 0.65, 0.8, 0.92, 1, 1.05, 1.15, 1.2, 1.25, 1.3, 1.35, 1.4)
        pressure = (6e5, 1e5 * discharge[k], 1e5)
    elseif k <= 21
        supply = (1.5, 2, 3, 4, 8, 12, 18, 25, 40)
        pressure = (1e5 * supply[k-12], 0.9e5, 1e5)
        humidity = (0.001, 0.003, 0.011)
    elseif k == 22
        ejector["area_throat"] = 2.2e-4
    elseif k == 23
        ejector["area_ratio_nozzle"] = 1.4
    elseif k == 24
        ejector["area_ratio_mixing"] = 5
    elseif k <= 28
        losses = ("loss_primary", "loss_secondary", "loss_expansion", "loss_mixing")
        ejector[losses[k-24]] = 0.73
        pressure = (1.5e6, 1.1e5, 1e5)
    elseif k == 29
        temperature = (375.0, 325.0, 330.0)
        humidity = (0.011, 0.004, 0.025)
    elseif k == 30
        area = (0.003, 0.002, 0.008)
    elseif k == 31
        pressure = (5e5, 1.21e5, 1.15e5)
        temperature = (315.0, 320.0, 302.0)
        humidity = (0.0, 0.0, 0.0)
    elseif k == 32
        pressure = (6e5, 1e5, 1e5)
        temperature = (320.0, 320.0, 320.0)
        humidity = (0.004, 0.004, 0.004)
    end
    ejector["area_A"], ejector["area_B"], ejector["area_S"] = area
    for (i, tag) in enumerate(("supply", "sink", "secondary"))
        reservoir = parts[tag]
        reservoir["reservoir_pressure"] = pressure[i]
        reservoir["reservoir_temperature"] = temperature[i]
        reservoir["area_A"] = area[i]
        if domain == "MA"
            reservoir["humidity"] = humidity[i]
        end
    end
    return case
end

function compare(domain, k, solver)
    case = ejector_case(domain, k)
    case.params["block"][end]["linear_solver"] = solver
    result = run_case(case)
    outputs = result.outputs["net"]
    if domain == "MA"
        outputs = outputs[[1, 2, 4, 5, 7, 8, 10, 11, 12, 3, 6, 9], :]
        @test maximum(abs, outputs[10, :] + outputs[11, :] + outputs[12, :]) < 1e-12
    end
    file = "simscape_lib_fluid_systems_ejectors_$(domain)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    count = domain == "MA" ? 12 : 9
    @test size(reference) == (count + 1, 101)
    @test size(outputs) == (count, 101)
    @test maximum(abs, result.t - reference[1, :]) < 1e-12
    @test maximum(abs, outputs[1, :] + outputs[3, :] + outputs[5, :]) < 1e-12
    for (i, signal) in enumerate(split(rows[1], ',')[2:end])
        expected = reference[i+1, :]
        error = maximum(abs, outputs[i, :] - expected)
        scale = maximum(abs, expected)
        if scale < 1e-10
            @test error < 1e-10
        else
            ratio = error / scale
            println("EJECTOR $domain $solver $k $signal simscape=$ratio")
            @test ratio < 1e-6
        end
    end
    @test maximum(abs, outputs[2, :] + outputs[4, :] + outputs[6, :]) < 1e-7
    @test minimum(outputs[1, :]) > 0
    @test maximum(outputs[3, :]) < 0
    @test minimum(outputs[5, :]) > 0
end

@testset "506d 기체·습공기 이젝터" begin
    for solver in ("dense", "sparse"), domain in ("G", "MA"), k in 1:32
        @testset "$solver $domain $k" begin
            compare(domain, k, solver)
        end
        flush(stdout)
    end
end

end
