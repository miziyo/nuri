# 503m 구동·흡입·토출 압력과 두 유량을 R2026a의 33개 유압 회로와 대조한다.
module JetPumpHBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function jet_case(k, solver)
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "jet_pump_h.toml"))
    drive, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    pump = parts["pump"]
    pump["model"] = "simscape_r2026a"
    drive["bias"] = (1e6, 5e5, 4e5, 8e5, 2e6, 3.5e5, 3.2e5, 3.1e5, 3.01e5, 3.001e5, 300010, 300005,
        6e5, 1e6, 1e6, 1e6, 1e6, 1e6, 6e5, 1.6e6, 8e5, 8e5, 8e5, 8e5, 4e5, 4e5, 4e5, 4e5, 4e5, 4e5,
        300005, 300005, 300005)[k]
    parts["outlet"]["commanded_pressure"] = (2.9e5, 3e5, 3e5, 2.6e5, 2.5e5, 3e5, 3e5, 3e5, 3e5, 3e5,
        3e5, 3e5, 2e5, 2.9e5, 2.9e5, 2.9e5, 2.9e5, 2.9e5, 0, 9.9e5, 2.9e5, 2.9e5, 3e5, 3e5, 3.1e5,
        3.5e5, 2.5e5, 2.1e5, 1e5, 0, 3e5, 3e5, 3e5)[k]
    if k == 14
        pump["A_n"] = 7e-5
        pump["A_th"] = 2e-4
    elseif k == 15
        pump["a"] = 0.5
    elseif k == 16
        pump["K_n"] = 0.25
        pump["K_en"] = 0.1
        pump["K_th"] = 0.2
        pump["K_di"] = 0.4
    elseif k in (17, 33)
        parts["fluid"]["density"] = 980.0
    elseif k == 18
        parts["fluid"]["viscosity_kin"] = 5e-5
    elseif k in (19, 20)
        parts["delivery"]["commanded_pressure"] = k == 19 ? 0.0 : 1e6
    elseif 21 <= k <= 24
        drive["amplitude"] = (1e5, 2e5, 4e5, 3e5)[k - 20]
        if k == 24
            parts["second"]["nodes"][1] = "line"
            push!(net["component"], Dict{String,Any}("name" => "loss", "type" => "linear_hydraulic_resistance",
                "nodes" => ["discharge", "line"], "resistance" => 1e7))
        end
    elseif k == 31
        pump["K_n"] = 0.3
    elseif k == 32
        pump["A_n"] = 7e-5
    end
    return case, parts
end

function compare(k, solver)
    case, parts = jet_case(k, solver)
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_jet_pump_h_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (7, 101)
    @test size(ref) == (8, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(("q_A", "mdot_A", "q_S", "mdot_S", "p_A", "p_S", "p_P"))
        target = ref[i + 1, :]
        if maximum(abs, target) < 1e-10
            @test maximum(abs, y[i, :]) < 1e-10
        else
            ratio = maximum(abs, y[i, :] - target) / maximum(abs, target)
            println("JET_H $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    rho = parts["fluid"]["density"]
    @test maximum(abs, y[2, :] - rho .* y[1, :]) < 1e-12
    @test maximum(abs, y[4, :] - rho .* y[3, :]) < 1e-12
    if k == 24
        @test maximum(abs, 3e5 .- y[6, :] - 1e7 .* y[3, :]) < 1e-6
    end
    pump = parts["pump"]
    nozzle = get(pump, "A_n", 1e-4)
    loss = 1 + get(pump, "K_n", 0.05)
    minimum_Pa = minimum(ref[6, :] .+ 101325 .- loss * rho / 2 .* (ref[2, :] ./ nozzle).^2)
    pump["model"] = "checked"
    if k in (1, 5, 14, 17, 18, 19, 21, 22, 23, 24)
        @test minimum_Pa < 0
        @test_throws DomainError run_case(case)
    elseif k in (12, 31, 32, 33)
        @test maximum(run_case(case).outputs["net"][1, :]) < minimum(y[1, :])
    else
        @test minimum_Pa > 0
        @test run_case(case).outputs["net"] ≈ y rtol=1e-10
    end
end

@testset "503m 유압 제트 펌프" begin
    for solver in ("dense", "sparse"), k in 1:33
        @testset "$solver $k" begin
            compare(k, solver)
        end
        flush(stdout)
    end
end

end
