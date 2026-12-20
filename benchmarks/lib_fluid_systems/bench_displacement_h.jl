# 503k 정·역회전, 누설과 마찰, 조절 변위를 R2026a와 비교한다.
module DisplacementHBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function machine_case(kind, k, solver)
    variable = startswith(kind, "Variable")
    series = variable ? "variable" : "fixed"
    device = endswith(kind, "Motor") ? "motor" : "pump"
    name = "$(series)_displacement_$(device)_h.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    speed = blocks["speed"]
    net = blocks["net"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    pump = parts["machine"]
    dp = (1e7, 1e7, -1e7, -1e7, 0, 0, 1e7, 1e7, 1e7, 5e4,
        5e6, 5e6, 5e6, 5e6, 5e6, 0, 1e7, 5e6, 1e7, 5e6,
        5e6, 5e6, 5e6, 5e6, 5e6, 5e6, 5e6, 5e6, 5e6, 5e6,
        5e6, 5e6, 5e6, 5e6, 3e6, 6e6, 10, 4e6, 4e6, 4e6)[k]
    speed["bias"] = (188, -188, 188, -188, 0, 188, 0, 1, 5, 188,
        100, 100, 100, 100, 100, 0, 0, 0, 188, -100,
        0.01, 1e-4, 1e-6, 1e-9, 100, 100, 100, 100, 100, 100,
        100, 100, 100, 100, 0.001, 77, -56, 100, 80, 80)[k]
    parts["high"]["commanded_pressure"] = 1e5 + max(0, dp)
    parts["low"]["commanded_pressure"] = 1e5 - min(0, dp)
    if k == 12
        parts["fluid"]["density"] = 870.0
        parts["fluid"]["viscosity_kin"] = 30e-6
    elseif k == 13
        pump[variable ? "D_max" : "D"] = 18e-6 / (2π)
    elseif k == 14
        pump["w_nominal"] = 125.0
        pump["pr_nominal"] = 8e6
        pump["dens_nominal"] = 830.0
        pump["visc_nominal"] = 24e-6
        pump["efficiency_vol"] = 0.82
    elseif k == 15
        pump["torque_pressure_coeff"] = 1e-6
        pump["no_load_torque"] = 0.4
    elseif k in (16, 17, 18)
        speed["amplitude"] = 180.0
    elseif k in (33, 34, 39, 40)
        pump["mdl_type"] = "table"
        if k == 40
            pump["cntrl_mem_tab"] = [-0.005, -0.001, 0, 0.003, 0.008]
            pump["displ_tab"] = [-24, -9, 0, 18, 24] .* (1e-6 / (2π))
            pump["displacement_threshold"] = 1.5e-6 / (2π)
        end
    elseif k == 35
        pump["w_nominal"] = 125.0
    elseif k == 36
        pump["efficiency_vol"] = 1.0
        pump["no_load_torque"] = 0.0
        pump["torque_pressure_coeff"] = 0.0
    elseif k == 38
        pump["stroke_max"] = 0.01
        pump["displacement_threshold"] = 3e-6 / (2π)
    end
    if k in (19, 20, 32, 34)
        parts["meter"]["nodes"][2] = "line"
        push!(net["component"], Dict{String,Any}("name" => "loss", "type" => "linear_hydraulic_resistance",
            "nodes" => ["line", "p"], "resistance" => 2e9))
    end
    if variable
        if 25 <= k <= 30
            blocks["stroke"]["bias"] = (0.0, -0.005, 0.0025, 0.008, -0.008, 1e-5)[k - 24]
        elseif k in (31, 32, 33, 34, 38, 39, 40)
            blocks["stroke"]["bias"] = 0.0
            blocks["stroke"]["amplitude"] = k >= 39 ? 0.011 : 0.007
        end
    end
    return case, dp, parts["fluid"]["density"]
end

function compare(kind, k, solver)
    case, dp, rho = machine_case(kind, k, solver)
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_displacement_h_$(kind)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (4, 101)
    @test size(ref) == (5, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(("q", "mdot", "torque", "dp"))
        target = ref[i + 1, :]
        if maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, y[i, :] - target) / maximum(abs, target)
            println("DISPLACEMENT_H $solver $kind $k $signal simscape=$ratio")
            @test ratio < 1e-8
        end
    end
    @test maximum(abs, y[2, :] - rho .* y[1, :]) < 1e-12
    power = y[1, :] .* y[4, :] + y[3, :] .* vec(result.outputs["speed"])
    @test minimum(power) >= -1e-8
    if k == 36
        @test maximum(abs, power) < 1e-8
    elseif k in (19, 20, 32, 34)
        @test maximum(abs, dp .- y[4, :] - 2e9 .* y[1, :]) < 1e-6
    end
end

@testset "503k 구형 유압 용적 펌프와 모터" begin
    for solver in ("dense", "sparse"), kind in ("FixedPump", "FixedMotor", "VariablePump", "VariableMotor")
        cases = startswith(kind, "Variable") ? (1:40) : [1:24; 35:37]
        for k in cases
            @testset "$solver $kind $k" begin
                compare(kind, k, solver)
            end
            flush(stdout)
        end
    end
end

end
