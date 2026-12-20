# 502p 두 유압 챔버의 압축성, 공기 혼입, 끝단 힘을 Simscape 신호별로 비교한다.
module CompressibleCylinderHydraulicBenchmark

using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem
using Test

function cylinder_case(kind, k, solver)
    name = lowercase(kind) * "_acting_hydraulic_cylinder.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    speed, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    cylinder = parts["cylinder"]
    single = kind == "Single"
    pa = (1e6, 1e6, 1e6, 2e6, 1e6, 1e6, 2e6, 2e6, 1e6, 1e6, 1e6, 1e6,
        1.2e6, 1.2e6, 1e6, 1e6, 2e6, 2e6, 3e6, 3e6)
    pb = (1e6, 5e5, 2e6, 7e5, 1e6, 1e6, 8e5, 8e5, 1e6, 1e6, 1e6, 1e6,
        3e6, 3e6, 1e6, 1e6, 1.5e6, 1.5e6, 1.9e6, 1.9e6)
    speed["bias"] = (0, 0.02, -0.02, 0, 0, 0, 0.04, -0.04, 0.08, -0.08, 0, 0,
        0.04, -0.04, 0.08, -0.08, 0.01, 0.01, 0, 0)[k]
    speed["amplitude"] = (0, 0, 0, 0, 0.07, -0.07, 0, 0, 0, 0, 0.23, -0.23,
        0, 0, 0, 0, 0, 0, 0.03, 0.03)[k]
    parts["supply"]["commanded_pressure"] = pa[k]
    if !single
        parts["sink"]["commanded_pressure"] = pb[k]
    end
    cylinder["init_pos"] = k in (1, 4) ? 0.0 : k <= 6 ? 0.05 : 0.04
    if k >= 7
        cylinder["stroke"] = 0.08
        cylinder["stiff"] = 5e5
        cylinder["D"] = 120
        cylinder["transition"] = 3e-4
        if single
            cylinder["area"] = 0.0013
            cylinder["dead_vol"] = 8e-5
            cylinder["init_pressure"] = 4e5
        else
            cylinder["area_A"] = 0.0013
            cylinder["area_B"] = 0.0009
            cylinder["dead_vol_A"] = 8e-5
            cylinder["dead_vol_B"] = 6e-5
            cylinder["init_pressure_A"] = 4e5
            cylinder["init_pressure_B"] = 3e5
        end
    end
    if k >= 17
        cylinder["k_sh"] = 1.25
        cylinder["init_pos"] = k <= 18 ? 0.025 : 0.035
        parts["loss_a"]["resistance"] = 3e10
        if !single
            parts["loss_b"]["resistance"] = 3e10
        end
        if iseven(k)
            parts["fluid"]["alpha"] = 0.005
        end
    elseif k >= 13
        cylinder["or"] = "negative"
    end
    return case
end

function compare(kind, k, solver)
    result = run_case(cylinder_case(kind, k, solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_hydraulic_cylinders_h_$(kind)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    single = kind == "Single"
    labels = single ? ("q_A", "mdot_A", "force", "x") : ("q_A", "mdot_A", "q_B", "mdot_B", "force")
    @test size(ref) == (length(labels) + 1, 101)
    @test size(y) == (length(labels), 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    @test maximum(abs, y[2, :] - 870 * y[1, :]) < 1e-12
    if !single
        @test maximum(abs, y[4, :] - 870 * y[3, :]) < 1e-12
    end
    for (i, signal) in enumerate(labels)
        target = ref[i + 1, :]
        if maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, target - y[i, :]) / maximum(abs, target)
            println("CYLINDER_H $kind $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    if k in (11, 12)
        force = y[single ? 3 : 5, :]
        @test maximum(abs, force) > 10000
        @test minimum(y[1, :]) < 0 < maximum(y[1, :])
    end
end

@testset "502p 압축성 유압 실린더" begin
    for solver in ("dense", "sparse"), kind in ("Single", "Double"), k in 1:20
        @testset "$solver $kind $k" begin
            compare(kind, k, solver)
        end
        flush(stdout)
    end
end

end
