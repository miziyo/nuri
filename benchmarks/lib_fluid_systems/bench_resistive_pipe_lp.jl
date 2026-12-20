# 501e R2026a의 고정·가변 높이 저압 저항관과 비교한다. 상대 오차 1e-7, 정지 절대 오차 1e-12.
module LowPressurePipeBenchmark

using NuriCore: load_case, run_case
using Test
using NuriNetwork
using NuriSystem

const CASES = (("Fixed", "resistive_pipe_lp"), ("Variable", "variable_elevation_resistive_pipe_lp"))

function pipe_case(model, file, k, solver)
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file * ".toml"))
    blocks = case.params["block"]
    drive, net = blocks[1], blocks[end]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    pipe = parts["pipe"]
    drive["bias"] = (3e6, 1e6, 1e6 + 0.5, 1e6, 1.006e6, 1.02e6, 2.5e5, 1e6 - 2, 1e6,
        1e6 + 4200, 1e6 - 6500, 4.8e6, 1e6, 1e6, 1.025e6, 1e6)[k]
    drive["amplitude"] = (0, 0, 0, 35000, 18000, 0, 0, 0, 0, 2500, 4900, 75000, 0, 0, 35000, 120000)[k]
    if k == 2
        parts["sink"]["commanded_pressure"] = 3e6
    elseif k == 6
        parts["fluid"]["density"] = 810.0
        parts["fluid"]["viscosity_kin"] = 6e-5
    elseif k == 7
        parts["sink"]["commanded_pressure"] = 1.8e6
    elseif k == 12
        parts["sink"]["commanded_pressure"] = 4.79e6
    end
    za = 0.0
    zb = 0.0
    if k in (5, 6)
        za, zb = 0.4, 1.2
    elseif k in (7, 8)
        za, zb = 1.5, -0.25
    elseif k >= 10
        pipe["length"] = 2.4
        pipe["length_ad"] = 0.3
        pipe["roughness"] = 2e-5
        pipe["Re_lam"] = 1600
        pipe["Re_turb"] = 3600
        if k in (10, 11, 15)
            pipe["cs_type"] = "noncircular"
            pipe["area"] = 0.00023
            pipe["D_h"] = 0.014
            pipe["s_factor"] = 78
        else
            pipe["d_in"] = 0.015
        end
        if k == 12
            za, zb = 0.12, 0.95
        elseif k == 13
            za, zb = 1.0, 1.0
        elseif k == 14
            za, zb = 0.1, 1.1
        elseif k == 15
            za, zb = 0.1, 0.4
        elseif k == 16
            za, zb = 0.5, -0.5
            pipe["g"] = 3.71
        end
    end
    if model == "Fixed"
        pipe["elevation_A"] = za
        pipe["elevation_B"] = zb
    else
        blocks[2]["bias"] = za
        blocks[3]["bias"] = zb
        if k < 13
            blocks[2]["amplitude"] = 0.0
            blocks[3]["amplitude"] = 0.0
        end
    end
    return case
end

function compare(model, file, k, solver)
    case = pipe_case(model, file, k, solver)
    result = run_case(case)
    y = result.outputs["net"]
    name = "simscape_lib_fluid_systems_resistive_pipe_lp_$(model)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", name))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(ref) == (3, 101)
    @test size(y) == (2, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    density = k == 6 ? 810.0 : 870.0
    @test maximum(abs, y[2, :] - density * y[1, :]) < 1e-12
    for (i, signal) in enumerate(("q", "mdot"))
        target = ref[i+1, :]
        if k == 9 || (k == 13 && model == "Fixed")
            @test maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, target - y[i, :]) / maximum(abs, target)
            println("RESISTIVE_PIPE_LP $model $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    if k in (4, 5, 12, 15, 16) || (k == 13 && model == "Variable")
        @test minimum(y[1, :]) < 0 < maximum(y[1, :])
    elseif k in (2, 7, 11, 14)
        @test maximum(y[1, :]) < 0
    elseif k != 9 && k != 13
        @test minimum(y[1, :]) > 0
    end
end

@testset "501e 저압 저항관" begin
    for solver in ("dense", "sparse"), (model, file) in CASES, k in 1:16
        @testset "$solver $model $k" begin
            compare(model, file, k, solver)
        end
        flush(stdout)
    end
end

end
