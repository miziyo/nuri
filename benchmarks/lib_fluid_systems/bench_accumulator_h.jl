# 504e 축압기의 충전·방전, 하한·상한 침투와 저항을 통한 압력 제어를 비교한다.
module HydraulicAccumulatorBenchmark

using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem
using Test

function accumulator_case(kind, k, solver)
    gas = kind == "Gas"
    name = gas ? "gas_charged_accumulator_h.toml" : "spring_loaded_accumulator_h.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    source, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    store = parts["store"]
    initial = (0.004, 0.002, 0.004, 0.003, 0.005, 0.001, 0.001, 0.003, 0.0003, 0.0032,
        0.0005, 0.003, 0.001, 0.001, 0.0006, 0.0024, 0.005, 0.0001, 0.0034, 0.001)[k]
    volume = gas ? "liquid_volume" : "fluid_volume"
    if !gas && k in (10, 12, 19)
        initial += 0.0005
    end
    if k == 17
        delete!(store, volume)
    else
        store[volume] = initial
    end
    if k >= 6 && k != 17
        store["capacity"] = 0.004
        store["pr_preload"] = k in (13, 14) ? 1.1e6 : 5e5
        store["stiff_coeff"] = 7e9
        store["penetr_coeff"] = 3e11
        if gas
            store["dead_volume"] = 0.0005
            store["k_sh"] = k in (13, 14) ? 1.0 : 1.25
        else
            store["pr_max"] = 2.1e6
        end
    end
    if k <= 17
        source["bias"] = (0, 0.002, -0.002, 0, 0, 0.001, -0.0004, 0, -0.00035, 0.0005,
            0, 0, 0, 0, 0.0004, -0.0004, 0)[k]
        source["amplitude"] = (0, 0, 0, 0.005, -0.005, 0, 0, 0.001, 0, 0,
            -0.00172, 0.00178, 0.004, -0.0033, 0, 0, 0)[k]
    else
        source["bias"] = (2e5, gas ? 14e6 : 3.4e6, 1.6e6)[k - 17]
        source["amplitude"] = 0
        parts["source"]["type"] = "hydraulic_pressure_source"
        parts["source"]["nodes"] = ["ground", "drive"]
        push!(net["component"], Dict{String,Any}("name" => "loss",
            "type" => "linear_hydraulic_resistance", "nodes" => ["drive", "inlet"], "resistance" => 1e9))
    end
    return case
end

# 스프링 19번에서 접촉 전에는 지수 감쇠한다. 접촉 후 침투량 z에 대해
# dt/dz = (R + D z) / (Δp − K z)를 적분한 식을 이분법으로 뒤집는다.
function spring_contact_flow(t)
    resistance = 1e9
    damping = 3e11
    stiffness = 7.4e9
    excess = 1.3e6
    limit = excess / stiffness
    contact = resistance / 4e8 * log(1.34e6 / excess)
    if t <= contact
        return 1.34e6 / resistance * exp(-4e8 * t / resistance)
    end
    lo = 0.0
    hi = limit
    for _ in 1:64
        z = (lo + hi) / 2
        elapsed = -(resistance + damping * limit) / stiffness * log1p(-z / limit) - damping * z / stiffness
        if elapsed < t - contact
            lo = z
        else
            hi = z
        end
    end
    return (excess - stiffness * lo) / (resistance + damping * lo)
end

function compare(kind, k, solver)
    case = accumulator_case(kind, k, solver)
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_accumulator_h_$(kind)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(ref) == (4, 101)
    @test size(y) == (3, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    @test maximum(abs, y[2, :] - 870 * y[1, :]) < 1e-12
    @test minimum(y[3, :]) > -101325
    for (i, signal) in enumerate(("q", "mdot", "pressure"))
        target = ref[i + 1, :]
        if maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, target - y[i, :]) / maximum(abs, target)
            println("ACCUMULATOR_H $solver $kind $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    if kind == "Spring" && k == 19
        exact = spring_contact_flow.(result.t)
        for (source, flow) in (("Julia", y[1, :]), ("R2026a", ref[2, :]))
            err = maximum(abs, flow - exact) / maximum(exact)
            println("SPRING_CONTACT $solver $source exact=$err")
            @test err < 1e-8
        end
    end
    if k >= 18
        drive = case.params["block"][1]["bias"]
        @test maximum(abs, y[3, :] + 1e9 * y[1, :] .- drive) < 1e-6
        @test abs(y[1, end]) < abs(y[1, 1])
    elseif k in (4, 5, 8, 11, 12, 13, 14)
        @test y[3, end] ≈ y[3, 1] rtol=1e-8
    end
end

@testset "504e 구형 유압 축압기" begin
    for solver in ("dense", "sparse"), kind in ("Gas", "Spring"), k in 1:20
        @testset "$solver $kind $k" begin
            compare(kind, k, solver)
        end
        flush(stdout)
    end
end

end
