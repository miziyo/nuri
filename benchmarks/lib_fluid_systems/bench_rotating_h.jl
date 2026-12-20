# 502m R2026a의 회전관 유량과 환형 피스톤 원심력을 비교한다. 신호별 상대 오차 1e-7, 영 신호는 1e-12다.
module RotatingHydraulicsBenchmark

using NuriCore: load_case, run_case
using Test
using NuriNetwork
using NuriSystem

function shaft_case(k, solver)
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "rotating_h.toml"))
    speed, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    pipe = parts["pipe"]
    piston = parts["piston"]
    speed["bias"] = (0, 200, -200, 100, 0, 0, 400, 300, 0, 0, 0, 50, 20, 0, 0, -300, 0, 0, 0, 0)[k]
    speed["amplitude"] = (0, 0, 0, 0, 400, 400, 0, 400, 400, 1, 0, 0, 300, 700, 600, 0, 1, 1, 1, 1)[k]
    drop = (2e5, 0, 0, -2e5, 0, -3e4, -11e4, 1e4, -1, 0, 0, 1, 200, -3e5, 75000, -5e4, 0, 0, 0, 0)[k]
    pb = k >= 19 ? 2e5 : 2e6
    parts["supply"]["commanded_pressure"] = pb + drop
    parts["sink"]["commanded_pressure"] = pb
    if k >= 7
        pipe["area"] = 0.00016
        pipe["r_B"] = 0.055
        pipe["C_d"] = 0.7
        pipe["Re_cr"] = 140
        piston["r_o"] = 0.08
        piston["r_i"] = 0.035
        piston["r_p"] = 0.04
        piston["density"] = 835
    end
    if k in (8, 9, 16)
        piston["or"] = "negative"
    end
    if 13 <= k <= 16
        parts["fluid"]["density"] = 815
        parts["fluid"]["viscosity_kin"] = 5e-5
    elseif k >= 17
        pipe["Re_cr"] = isodd(k) ? 12 : 1500
    end
    return case
end

function compare(k, solver)
    result = run_case(shaft_case(k, solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_rotating_h_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(ref) == (4, 101)
    @test size(y) == (3, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    density = 13 <= k <= 16 ? 815.0 : 870.0
    @test maximum(abs, y[2, :] - density * y[1, :]) < 1e-12
    for (i, signal) in enumerate(("q", "mdot", "force"))
        target = ref[i+1, :]
        if k == 11 || (i == 3 && k == 1)
            @test maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, target - y[i, :]) / maximum(abs, target)
            println("ROTATING_H $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    if k in (6, 14)
        @test minimum(y[1, :]) < 0 < maximum(y[1, :])
    end
    return y
end

@testset "502m 구형 유압 회전 부품" begin
    for solver in ("dense", "sparse")
        series = Matrix{Float64}[]
        for k in 1:20
            @testset "$solver $k" begin
                push!(series, compare(k, solver))
            end
            flush(stdout)
        end
        @test series[2] == series[3]
        @test series[10] == series[17] == series[18]
        @test series[19] == series[20]
        @test maximum(series[19][1, :]) > 2 * maximum(series[17][1, :])
    end
end

end
