# 500k R2026a의 티에 연결한 독립 계측기 세 개와 비교한다. 신호별 상대 오차 1e-7, 영 신호 절대 오차 1e-12.
module HydraulicTeeBenchmark

using NuriCore: load_case, run_case
using Test
using NuriNetwork
using NuriSystem

function tee_case(k, solver)
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "t_junction_h.toml"))
    blocks = case.params["block"]
    net = blocks[end]
    net["linear_solver"] = solver
    tee = only(filter(c -> c["name"] == "tee", net["component"]))
    if k <= 10 || k == 16
        states = ((3, 1, 1), (1, 3, 1), (1, 1, 3), (3, 1, 2), (1, 3, 2),
            (2, 3, 1), (3, 2, 1), (1, 2, 3), (2, 1, 3), (1, 1, 1))
        for i in 1:3
            blocks[i]["amplitude"] = 0.0
            blocks[i]["bias"] = k == 16 ? (2e6 + 0.5, 2e6, 2e6 - 2)[i] : 1e6 * states[k][i]
        end
    elseif k in (12, 15)
        for i in 1:3
            blocks[i]["amplitude"] = (20.0, 40.0, 50.0)[i]
        end
    end
    if 4 <= k <= 9 || k >= 13
        tee["main_diam"] = 0.015
        tee["branch_diam"] = 0.009
        tee["kp_ab"] = 1.2
        tee["kp_ba"] = 0.85
        tee["kp_aa1"] = 1.8
        tee["kp_a1a"] = 1.4
        tee["kp_a1b"] = 2.2
        tee["kp_ba1"] = 1.6
    end
    if k in (6, 8, 12, 14, 15, 16)
        tee["lam_spec"] = "reynolds"
        tee["Re_cr"] = 210
    elseif k == 13
        tee["B_lam"] = 0.987
    end
    return case
end

function compare(k, solver)
    case = tee_case(k, solver)
    result = run_case(case)
    y = result.outputs["net"]
    name = "simscape_lib_fluid_systems_hydraulic_tee_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", name))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(ref) == (7, 101)
    @test size(y) == (6, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for data in (y, ref[2:end, :])
        @test maximum(abs, sum(data[1:2:end, :]; dims=1)) < 1e-12
        @test maximum(abs, sum(data[2:2:end, :]; dims=1)) < 1e-10
        @test maximum(abs, data[2:2:end, :] - 870 * data[1:2:end, :]) < 1e-10
    end
    for (i, signal) in enumerate(split(rows[1], ',')[2:end])
        target = ref[i+1, :]
        if k == 10
            @test maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, target - y[i, :]) / maximum(abs, target)
            println("HYDRAULIC_TEE $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
end

@testset "500k 유압 티" begin
    for solver in ("dense", "sparse"), k in 1:16
        @testset "$solver $k" begin
            compare(k, solver)
        end
        flush(stdout)
    end
end

end
