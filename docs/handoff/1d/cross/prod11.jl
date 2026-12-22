using Test
const ROOT = pwd()
include(joinpath(ROOT,"test/cleanup.jl"))

using Test, NuriNetwork, NuriSystem
@show pathof(NuriNetwork)
include(abspath("packages/NuriNetwork/test/lib_fluid_systems/three_zone_pipe.jl"))
# 512a. R2026a의 물 회로와 비교한다. 원본은 simscape_lib_fluid_systems_three_zone_pipe.m으로 생성한다.
module ThreeZoneMovingReference
using Test, NuriNetwork, NuriSystem
using NuriCore: load_case, run_case

function make_case(k, solver)
    case = load_case(joinpath("examples/lib_fluid_systems/three_zone_pipe_2p.toml"))
    blocks = case.params["block"]
    net = last(blocks)
    net["linear_solver"] = solver
    parts = Dict(item["name"] => item for item in net["component"])
    initial = [320, 320, 500, 500, 0.25, 0.65, 340, 0.35, 320, 500, 320, 500][k]
    parts["ambient"]["temperature"] = [390, 295, 410, 590, 430, 380, 375, 417, 530, 320, 530, 320][k]
    blocks[1]["value"] = [0.1, -0.01, 0.006, -0.008, 0.03, -0.02, 0.2, 0.01, 0.05, 0.055, 0.007, 0.02][k]
    pipe = parts["pipe"]
    for name in ("supply", "sink")
        reservoir = parts[name]
        if initial < 1
            reservoir["energy_spec"] = "quality"
            reservoir["reservoir_quality"] = initial
            pipe["energy_spec"] = "quality"
            pipe["x_init"] = initial
        else
            reservoir["reservoir_temperature"] = initial
            pipe["T_init"] = initial
        end
    end
    if k in (9, 10)
        pipe["energy_spec"] = "quality"
        pipe["x_init"] = 0.5
    elseif k in (11, 12)
        pipe["T_init"] = 820 - initial
    end
    if k in (7, 8)
        pipe["hc_ext"] = 210.0
        pipe["fin_ratio_ext"] = 3.0
        pipe["eta_fin_ext"] = 0.7
        pipe["fin_ratio_int"] = 1.0
        pipe["eta_fin_int"] = 0.6
    end
    return case
end

function compare(k, solver)
    result = run_case(make_case(k, solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_three_zone_crosspipe_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(@__DIR__, file))
    signals = split(first(rows), ',')[2:end]
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (7, 101)
    @test size(ref) == (8, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = ref[i + 1, :]
        error = maximum(abs, y[i, :] - expected)
        ratio = error / (maximum(abs, expected)==0 ? 1.0 : maximum(abs, expected))
        println("3Z $solver $k $signal error=$ratio maxabs=$error index=$(argmax(abs.(y[i,:]-expected)))")
        flush(stdout)
    end
end

@testset "512a 3구역 관" begin
    for solver in ("dense","sparse"), k in (10,11,9,12)
        @testset "$solver $k" begin
            compare(k, solver)
        end
    end
end

end
# 512a. R2026a의 물 회로와 비교한다. 원본은 simscape_lib_fluid_systems_three_zone_pipe.m으로 생성한다.
module ThreeZoneExtra
using Test, NuriNetwork, NuriSystem
using NuriCore: load_case, run_case

function make_case(k, solver)
    case = load_case(joinpath("examples/lib_fluid_systems/three_zone_pipe_2p.toml"))
    blocks = case.params["block"]
    net = last(blocks)
    net["linear_solver"] = solver
    parts = Dict(item["name"] => item for item in net["component"])
    initial = [320, 320, 500, 500, 0.25, 0.65, 340, 0.35, 320, 500, 320, 500, 320, 500, 320, 500, 320, 500, 320, 500, 320, 500][k]
    parts["ambient"]["temperature"] = [390, 295, 410, 590, 430, 380, 375, 417, 530, 320, 530, 320, 460, 370, 400, 350, 490, 400, 560, 290, 520, 350][k]
    blocks[1]["value"] = [0.1, -0.01, 0.006, -0.008, 0.03, -0.02, 0.2, 0.01, 0.05, 0.055, 0.007, 0.02, .006, .067, .005, .075, .01, .085, .009, .06, .011, .063][k]
    pipe = parts["pipe"]
    for name in ("supply", "sink")
        reservoir = parts[name]
        if initial < 1
            reservoir["energy_spec"] = "quality"
            reservoir["reservoir_quality"] = initial
            pipe["energy_spec"] = "quality"
            pipe["x_init"] = initial
        else
            reservoir["reservoir_temperature"] = initial
            pipe["T_init"] = initial
        end
    end
    if iseven(k)
        pipe["energy_spec"] = "quality"
        pipe["x_init"] = 0.5
    elseif isodd(k)
        pipe["T_init"] = 820 - initial
    end
    if k in (7, 8)
        pipe["hc_ext"] = 210.0
        pipe["fin_ratio_ext"] = 3.0
        pipe["eta_fin_ext"] = 0.7
        pipe["fin_ratio_int"] = 1.0
        pipe["eta_fin_int"] = 0.6
    end
    return case
end

function compare(k, solver)
    result = run_case(make_case(k, solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_three_zone_crosspipe_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(@__DIR__, file))
    signals = split(first(rows), ',')[2:end]
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (7, 101)
    @test size(ref) == (8, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = ref[i + 1, :]
        error = maximum(abs, y[i, :] - expected)
        ratio = error / (maximum(abs,expected)==0 ? 1.0 : maximum(abs,expected))
        println("3Z $solver $k $signal error=$ratio maxabs=$error index=$(argmax(abs.(y[i,:]-expected)))")
        flush(stdout)
    end
end

@testset "512a 3구역 관" begin
    for solver in ("dense",), k in 13:22
        @testset "$solver $k" begin
            compare(k, solver)
        end
    end
end

end
include(abspath("benchmarks/lib_fluid_systems/bench_three_zone_pipe.jl"))
push!(ARGS, "run", "examples/lib_fluid_systems/three_zone_pipe_2p.toml")
include(abspath("bin/nuri.jl"))

