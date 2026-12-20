# 501g R2026a 상부 잔량의 차단 경계, 관의 배수와 재충전. 정수압 평형은 절대 오차로 검사한다.
module PartialVerticalBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function build_case(k, solver)
    file = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "partially_filled_vertical_pipe_lp.toml")
    case = load_case(file)
    drive, upstream, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    pipe = parts["pipe"]
    drive["bias"] = k == 7 ? 1.2e5 : k == 25 ? 1.5e5 : 1e5
    drive["amplitude"] = if k in (17, 18)
        2e4
    elseif k == 19
        8e4
    elseif k == 24
        2.2e5
    elseif k == 31
        3e4
    elseif k in (28, 29, 32, 33, 34, 35)
        5e4
    else
        0.0
    end
    downstream = if k in (2, 4)
        9e5
    elseif k in (8, 16)
        1.12e5
    elseif k == 10
        2.2e5
    elseif k in 32:34
        (1.3e5, 1.2e5, 1.4e5)[k-31]
    elseif k == 36
        1e5 + 870 * 9.80665 * 3
    else
        1e5
    end
    parts["outlet"]["commanded_pressure"] = downstream
    upstream["bias"] = (1, 1, 0, 0, 1e-4, 9e-5, 0, 0, 0, 0, 0, 0, 1e-4, 9e-5, 1, 1,
        0, 1, 1, 0.000100000001, 0.0001001, 0.00011, 0.001, 1, 0, 0, 0, 0, 0, 0.00014, 0.00014, 0, 0, 0, 0, 1)[k]
    upstream["amplitude"] = k in (30, 31) ? 1e-4 : 0.0
    if k >= 7
        merge!(pipe, Dict("length" => 10.0, "length_ad" => 3.0, "elevation_A" => 4.0,
            "elevation_B" => 1.0, "d_in" => 0.03))
    end
    if 11 <= k <= 23
        pipe["cs_type"] = "noncircular"
        merge!(pipe, Dict("D_h" => 0.014, "area" => 0.00023, "s_factor" => 78.0,
            "roughness" => 2e-5, "Re_lam" => 1600.0, "Re_turb" => 3600.0))
    end
    if k in (25, 26, 29)
        pipe["minimum_volume"] = 0.0066
    elseif k == 35
        merge!(pipe, Dict("length" => 4.5, "d_in" => 0.018, "length_ad" => 2.0,
            "elevation_A" => 0.5, "elevation_B" => -0.6))
    elseif k == 27
        merge!(pipe, Dict("d_in" => 0.011, "elevation_A" => 3.2, "length_ad" => 0.5,
            "minimum_volume" => 0.0003))
    end
    if k == 9
        parts["fluid"]["density"] = 980.0
        parts["fluid"]["viscosity_kin"] = 8e-5
    elseif k in (12, 16)
        parts["fluid"]["viscosity_kin"] = 5e-5
    end
    return case, parts["fluid"]["density"]
end

function compare(k, solver)
    case, density = build_case(k, solver)
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_partial_lp_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (5, 101)
    @test size(ref) == (6, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(("q_A", "mdot_A", "q_B", "mdot_B", "level"))
        target = ref[i + 1, :]
        scale = maximum(abs, target)
        error = maximum(abs, y[i, :] - target)
        # 유량이 0인 회로와 정수압 평형에는 1e-13 m³/s 또는 그에 대응하는 질량 유량 한계를 쓴다.
        if scale < 1e-12
            println("PARTIAL_LP $solver $k $signal absolute=$error")
            @test error < (i in (2, 4) ? 1e-10 : 1e-13)
        else
            ratio = error / scale
            println("PARTIAL_LP $solver $k $signal simscape=$ratio")
            @test ratio < 1e-6
        end
    end
    @test maximum(abs, y[2, :] - density .* y[1, :]) < 1e-12
    @test maximum(abs, y[4, :] - density .* y[3, :]) < 1e-12
    @test 0 < minimum(y[5, :]) <= maximum(y[5, :]) <= y[5, 1] + 1e-12
end

@testset "501g 저압 부분 충전 수직관" begin
    for solver in ("dense", "sparse"), k in 1:36
        @testset "$solver $k" begin
            compare(k, solver)
        end
        flush(stdout)
    end
end

end
