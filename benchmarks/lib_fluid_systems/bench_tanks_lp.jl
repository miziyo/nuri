# 504f 두 저압 탱크에서 유입량, 질량 유량, 압력과 체적을 함께 대조한다.
module TanksLPBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function tank_case(k, solver)
    fixed = k <= 24
    i = fixed ? k : k - 24
    file = fixed ? "constant_head_tank_lp.toml" : "tank_lp.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file))
    source, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    tank = parts["store"]
    source["bias"] = i <= 12 ? (0, 0.001, -0.001, 1e-9, 1e-7, 1e-6, 5e-6, 1e-5, 2e-5, 4e-5, -1e-5,
        3e-4)[i] : 0.0
    source["amplitude"] = 13 <= i <= 20 ? (0.001, 1e-5, 0.002, 3e-4, 1e-3, 1e-3, 1e-3, 1e-3)[i - 12] : 0.0
    if i >= 31
        tank["press"] = 3e5
        tank["volume"] = (0.0004, 0.0008, 0.0001, 0.001, 0.02, 0.001, 0.02, 0.006)[i - 30]
        source["bias"] = (0.0, 0.0, 0.001, -0.0008, -0.001, 0.001, 0.001, -0.0002)[i - 30]
        if i >= 35
            tank["fluid_level_tab"] = [0, 0.05, 0.15]
            tank["fluid_volume_tab"] = [0, 0.006, 0.012]
            tank["extrap_method"] = i >= 37 ? "constant" : "linear"
        end
    elseif i >= 15
        tank["press"] = 3e5
        tank["pipe_diam"] = 0.012
        tank["loss_coeff"] = 2.5
        tank["volume"] = 0.008
        if fixed
            tank["fluid_level"] = 0.35
        else
            tank["tank_area"] = 0.4
        end
        if i == 16
            tank["loss_coeff"] = 0.2
            source["bias"] = -0.0002
        elseif i == 17
            parts["fluid"]["density"] = 980.0
        elseif i == 18
            parts["fluid"]["viscosity_kin"] = 5e-5
        elseif i == 19
            tank["g"] = 3.72
        elseif i == 20
            tank["pipe_diam"] = 0.03
        elseif i >= 25
            tank["volume"] = 0.02
            source["amplitude"] = (0.01, 1e-3, 0.003, 0.02, 0.0, 0.0)[i - 24]
            if i >= 27
                tank["fluid_level_tab"] = [0, 0.02, 0.12, 0.15, 0.4]
                tank["fluid_volume_tab"] = [0, 0.012, 0.021, 0.024, 0.06]
            else
                tank["fluid_level_tab"] = collect(0.0:0.02:0.3)
                tank["fluid_volume_tab"] = [0, 0.0028, 0.0065, 0.0114, 0.0176, 0.0252, 0.0344, 0.0436, 0.0512,
                    0.0574, 0.0623, 0.066, 0.0688, 0.0707, 0.072, 0.0727]
            end
        end
    end
    driven = i in (21, 22, 23, 24, 29, 30)
    if driven
        source["bias"] = i <= 24 ? (1e6, 0, 3e5, 300050)[i - 20] : (5e5, 1e5)[i - 28]
        parts["source"]["type"] = "hydraulic_pressure_source"
        parts["source"]["nodes"] = ["ground", "drive"]
        push!(net["component"], Dict{String,Any}("name" => "loss", "type" => "linear_hydraulic_resistance",
            "nodes" => ["drive", "inlet"], "resistance" => 5e8))
    end
    return case, source, parts, driven
end

function compare(k, solver)
    case, source, parts, driven = tank_case(k, solver)
    tank = parts["store"]
    if k in (49, 51, 52)
        @test_throws DomainError run_case(case)
        tank["pressure_check"] = "none"
    end
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_tanks_lp_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (4, 101)
    @test size(ref) == (5, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(("q", "mdot", "p", "volume"))
        target = ref[i + 1, :]
        if maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, y[i, :] - target) / maximum(abs, target)
            println("TANK_LP $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    @test (minimum(ref[4, :]) <= -101325) == (k in (49, 51, 52))
    @test maximum(abs, y[2, :] - parts["fluid"]["density"] .* y[1, :]) < 1e-12
    if driven
        @test maximum(abs, source["bias"] .- y[3, :] - 5e8 .* y[1, :]) < 1e-6
    else
        start = get(tank, "volume", k <= 24 ? 0.2 : 0.02)
        integral = start .+ source["bias"] .* result.t .+ source["amplitude"] / (2π) .* (1 .- cospi.(2 .* result.t))
        @test maximum(abs, y[4, :] - integral) < 1e-11
    end
end

@testset "504f 저압 탱크" begin
    for solver in ("dense", "sparse"), k in 1:62
        @testset "$solver $k" begin
            compare(k, solver)
        end
        flush(stdout)
    end
end

end
