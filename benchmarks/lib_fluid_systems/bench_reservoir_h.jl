# 505b 두 포트의 유량과 압력, 저장조 잔량을 101개 시각에서 비교한다.
module ReservoirHBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function reservoir_case(k, solver)
    file = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "reservoir_h.toml")
    case = load_case(file)
    source, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    store = parts["store"]
    source["bias"] = k <= 12 ? (0, 0.001, -0.001, 0, 0, 1e-9, 1e-7, 1e-6, 5e-6, 1e-5, -1e-5, 2e-5)[k] : 0.0
    source["amplitude"] = 13 <= k <= 20 ? (0.001, 1e-5, 0.002, 0.001, 0.001, 0.0003, 2e-5, 5e-5)[k - 12] : 0.0
    if k in (4, 5)
        parts["outlet"]["commanded_flow_rate"] = k == 4 ? 0.001 : -0.001
    elseif k >= 18
        parts["outlet"]["commanded_flow_rate"] = (-0.001, 0.0003, -0.0002, 0, -0.0002, 0.0003, 0)[k - 17]
    end
    if k >= 15
        store["press"] = 3e5
        store["init_volume"] = k == 18 ? 0.0004 : 0.008
        store["ret_diam"] = k == 20 ? 0.032 : 0.012
        store["loss_coeff"] = k == 20 ? 3.0 : 2.5
        if k == 16
            store["loss_coeff"] = 0.2
        elseif k == 17
            parts["fluid"]["density"] = 990.0
            parts["fluid"]["viscosity_kin"] = 6e-5
        elseif k == 19
            parts["fluid"]["viscosity_kin"] = 8e-5
        end
    end
    if k >= 21
        source["bias"] = (1e6, 0, 3e5, 300050)[k - 20]
        parts["source"]["type"] = "hydraulic_pressure_source"
        parts["source"]["nodes"] = ["ground", "drive"]
        push!(net["component"], Dict{String,Any}("name" => "loss", "type" => "linear_hydraulic_resistance",
            "nodes" => ["drive", "inlet"], "resistance" => 5e8))
    end
    return case, source, parts
end

function compare(k, solver)
    case, source, parts = reservoir_case(k, solver)
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_reservoir_h_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (7, 101)
    @test size(ref) == (8, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(("q_r", "mdot_r", "q_s", "mdot_s", "p_r", "p_s", "volume"))
        target = ref[i + 1, :]
        if maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, y[i, :] - target) / maximum(abs, target)
            println("RESERVOIR_H $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    rho = parts["fluid"]["density"]
    @test maximum(abs, y[2, :] - rho .* y[1, :]) < 1e-12
    @test maximum(abs, y[4, :] - rho .* y[3, :]) < 1e-12
    @test minimum((y[5, :] - y[6, :]) .* y[1, :]) >= -1e-12
    supply = parts["outlet"]["commanded_flow_rate"]
    start = get(parts["store"], "init_volume", 0.02)
    if k >= 21
        @test maximum(abs, source["bias"] .- y[5, :] - 5e8 .* y[1, :]) < 1e-6
        rate = supply + y[1, 1]
    else
        rate = supply + source["bias"]
    end
    integral = start .+ rate .* result.t .+ source["amplitude"] / (2π) .* (1 .- cospi.(2 .* result.t))
    @test maximum(abs, y[7, :] - integral) < 1e-11
    if k == 18
        @test y[7, end] ≈ -0.0006 atol=1e-11
        @test maximum(abs, y[6, :] .- 3e5) < 1e-8
    end
    # 큰 가압 압력이 작은 배관 손실의 상대 오차를 가리지 않게 압력 차도 검사한다.
    drop = ref[6, :] - ref[7, :]
    if maximum(abs, drop) > 0
        err = maximum(abs, y[5, :] - y[6, :] - drop) / maximum(abs, drop)
        println("RESERVOIR_H $solver $k return_loss simscape=$err")
        @test err < 1e-7
    end
end

@testset "505b 구형 유압 저장조" begin
    for solver in ("dense", "sparse"), k in 1:24
        @testset "$solver $k" begin
            compare(k, solver)
        end
        flush(stdout)
    end
end

end
