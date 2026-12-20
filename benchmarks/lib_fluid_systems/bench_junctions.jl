# 500l 이음의 각 포트를 통과하는 유량을 R2026a의 101시점과 각각 비교한다.
module JunctionBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function junction_case(fluid, shape, k, solver)
    name = lowercase("$(shape)_junction_$(fluid)")
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "$name.toml"))
    net = only(case.params["block"])
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    junction = parts["junction"]
    cross = shape == "Cross"
    tee = shape == "T"
    constant = tee && 13 <= k <= 18
    slow = tee && k >= 19 || cross && 9 <= k <= 16 || shape == "Y" && k > 2
    air = fluid == "MA"
    n = cross ? 4 : 3
    ref = shape == "Y" ? 2 : mod1(k, n)
    split = shape == "Y" ? isodd(k) : mod1(k, 2n) <= n
    letters = ("a", "b", "c", "d")
    sign = split ? 1 : -1
    direction = split ? "diverging_from_" : "converging_to_"
    junction["configuration"] = direction * letters[ref]
    main = tee && k in (1, 4) ? 0.01 : 0.00033
    side = tee && k in (1, 4) ? 0.01 : 0.00016
    junction["area_main"] = main
    junction[cross ? "area_side" : "area_branch"] = side
    if cross
        junction["k_converging_straight"] = [0.91, 0.52]
        junction["k_converging_turning"] = [2.3, 1.91]
        junction["k_perpendicular_straight"] = [0.81, 1.19]
        junction["k_perpendicular_turning_in"] = [1.21, 1.62]
        junction["k_perpendicular_turning_out"] = [1.68, 2.01]
        junction["k_colliding_straight"] = [1.83, 1.45]
        junction["k_colliding_turning"] = [2.28, 1.29]
    elseif constant
        junction["junction_spec"] = "constant"
        junction["loss_coeff_A"] = 0.88
        junction["loss_coeff_B"] = 1.37
        junction["loss_coeff_C"] = 2.63
    elseif !tee || k > 6
        junction["junction_spec"] = "custom"
        junction["k_main_diverge"] = 0.65
        junction["k_branch_diverge"] = 1.7
        junction["k_main_converge"] = 0.91
        junction["k_branch_converge"] = 2.3
    end
    p0 = air ? (constant ? 101325.0 : 1.25e5) : 4e5
    scale = air ? (slow ? 4.0 : 800.0) : (slow ? 1.0 : 22000.0)
    delta = [0.31, 0.13, 0.0, 0.19] .* sign
    delta[ref] = sign
    if cross && k >= 17
        config = ("perpendicular_a", "perpendicular_b", "perpendicular_c", "perpendicular_d",
            "colliding_to_branch", "colliding_to_main")
        junction["configuration"] = config[k-16]
        relative = k >= 21 ? [0.0, -0.94, 0.15, -0.72] : [0.0, 0.15, -1.0, -0.83]
        delta = circshift(relative, ref-1)
    end
    mixed = (k > 2 && !slow) || shape == "Y"
    for i in 1:n
        tank = parts["tank_" * letters[i]]
        tank["reservoir_pressure"] = p0 + scale * delta[i]
        if fluid != "IL"
            area = cross ? (isodd(i) ? main : side) : (i == 3 ? side : main)
            tank[air ? "area_A" : "area"] = area
            tank["reservoir_temperature"] = mixed ? (326.0, 301.0, 318.0, 331.0)[i] : 307.0
            if air
                tank["humidity"] = mixed ? (0.006, 0.003, 0.004, 0.009)[i] : 0.004
            end
        end
    end
    return case
end

function compare(fluid, shape, k, solver)
    result = run_case(junction_case(fluid, shape, k, solver))
    values = result.outputs["net"]
    file = "simscape_lib_fluid_systems_junctions_$(fluid)_$(shape)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    labels = split(first(rows), ',')[2:end]
    stride = fluid == "IL" ? 1 : fluid == "TL" ? 2 : 3
    @test size(values) == (stride * (shape == "Cross" ? 4 : 3), 101)
    @test size(ref) == (size(values, 1) + 1, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(labels)
        target = ref[i+1, :]
        ratio = maximum(abs, values[i, :] - target) / maximum(abs, target)
        println("JUNCTION $fluid $shape $solver $k $signal simscape=$ratio")
        @test ratio < 1e-6
    end
    for i in 1:stride
        flows = values[i:stride:end, :]
        @test maximum(abs, sum(flows; dims=1)) <= 1e-9 * maximum(abs, flows) + 1e-12
    end
end

@testset "500l T·Y·십자 이음" begin
    for fluid in ("IL", "TL", "MA"), solver in ("dense", "sparse"), (shape, count) in (("T", 24), ("Y", 4), ("Cross", 22))
        for k in 1:count
            @testset "$fluid $shape $solver $k" begin
                compare(fluid, shape, k, solver)
            end
            flush(stdout)
        end
    end
end

end
