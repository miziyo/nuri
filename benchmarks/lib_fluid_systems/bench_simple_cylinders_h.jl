# 502o 단순 실린더의 무손실 행정과 양 끝단의 비탄성 감쇠를 실측 신호별로 비교한다.
module SimpleCylinderHydraulicBenchmark

using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem
using Test

function cylinder_case(kind, k, solver)
    name = lowercase(kind) * "_acting_hydraulic_cylinder_simple.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    speed, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    cylinder = parts["cylinder"]
    single = kind == "Single"
    pa = (1e6, 1e6, 1e6, -2e4, 1e6, 1e6, 2e6, 2e6, 0, 0, 0, 0, 1.2e6, 1.2e6, 0, 0)
    pb = (1e6, 5e5, 2e6, 7e5, 1e6, 1e6, 8e5, 8e5, 0, 0, 0, 0, 3e6, 3e6, 0, 0)
    speed["bias"] = (0, 0.02, -0.02, 0, 0, 0, 0.04, -0.04, 0.08, -0.08, 0, 0, 0.04, -0.04, 0.08, -0.08)[k]
    speed["amplitude"] = (0, 0, 0, 0, 0.07, -0.07, 0, 0, 0, 0, 0.23, -0.23, 0, 0, 0, 0)[k]
    parts["supply"]["commanded_pressure"] = pa[k]
    if !single
        parts["sink"]["commanded_pressure"] = pb[k]
    end
    cylinder["init_pos"] = k in (1, 4) ? 0.0 : k <= 6 ? 0.05 : 0.04
    if k >= 7
        cylinder["stroke"] = 0.08
        cylinder["penetr_coeff"] = 2e6
        if single
            cylinder["area"] = 0.0013
        else
            cylinder["area_A"] = 0.0013
            cylinder["area_B"] = 0.0009
        end
    end
    if k >= 13
        cylinder["or"] = "negative"
    end
    return case
end

function compare(kind, k, solver)
    result = run_case(cylinder_case(kind, k, solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_simple_cylinders_h_$(kind)_$(lpad(k, 2, '0')).csv"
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
            println("SIMPLE_H $kind $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    if k in (9, 10, 11, 12, 15, 16)
        force = y[single ? 3 : 5, :]
        direction = k >= 13 ? -1 : 1
        @test minimum(direction * force .* y[1, :]) >= -1e-10
        @test maximum(abs, force) > 1000
        if k in (11, 12)
            @test maximum(abs, force[52:end]) < 1e-8
        end
    end
end

@testset "502o 단순 유압 실린더" begin
    for solver in ("dense", "sparse"), kind in ("Single", "Double"), k in 1:16
        @testset "$solver $kind $k" begin
            compare(kind, k, solver)
        end
        flush(stdout)
    end
end

end
