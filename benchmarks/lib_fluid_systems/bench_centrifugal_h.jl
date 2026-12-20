# 503n 원심 펌프의 회전·정지·역회전, 한계 양정 및 특이점 검증.
module CentrifugalPumpHBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function pump_case(k, solver)
    name = "centrifugal_pump_h.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    speed, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    pump = parts["machine"]
    cutoff = 920 * (0.8 * 326.8 - 2.136e5 * (130 / 60000)^2)
    dp = (0, 5e4, 1e5, 1.5e5, 2e5, 2.3e5, 2.4e5, 2.5e5, 3e5, 5e5, -1e5, 0, 1e5, -1e5, 0, 1e5, -1e5,
        0, 5e4, 1e5, 2e5, 5e5, 1e5, 1e5, 1e5, 1e5, 1e5, 1e5, 1e5, 1e5, 1e5, 1e5, 1e5, 0, 1e5, 2e5,
        -1, 1, cutoff - 1, cutoff + 1, 1e5, 0, -1e5, 1e5, 3e5, 0)[k]
    rpm = 12 <= k <= 14 ? 0 : 15 <= k <= 17 ? -1770 : 18 <= k <= 20 ? 885 : k in (21, 22) ? 2800 : 1770
    speed["bias"] = rpm * π / 30
    parts["high"]["commanded_pressure"] = 1e5 + max(0, dp)
    parts["low"]["commanded_pressure"] = 1e5 - min(0, dp)
    if k == 23
        parts["fluid"]["density"] = 850.0
    elseif k == 24
        parts["fluid"]["viscosity_kin"] = 32e-6
    elseif k == 25
        pump["c_f"] = 0.95
    elseif k == 26
        pump["T_const"] = 0.26
        pump["trq_press_coeff"] = 3e-6
    elseif k in (27, 45)
        pump["leak_resistance"] = 2e8
    elseif k == 28
        pump["ref_density"] = 850.0
    elseif k == 29
        pump["design_del"] = 85 / 60000
        pump["ref_velocity"] = 1450π / 30
    elseif k == 30
        pump["c_1"] = 300.0
        pump["c_2"] = 2e4
        pump["c_3"] = 1.2e7
        pump["c_4"] = 1e6
    elseif 31 <= k <= 33
        speed["amplitude"] = (40, 100, 150)[k - 30]
    elseif 34 <= k <= 36
        parts["meter"]["nodes"][2] = "line"
        push!(net["component"], Dict{String,Any}("name" => "loss", "type" => "linear_hydraulic_resistance",
            "nodes" => ["line", "p"], "resistance" => 3e7))
    elseif 41 <= k <= 43
        speed["bias"] = 0.0
        speed["amplitude"] = 185.0
        speed["phase"] = k == 42 ? 0.123 : 0.0
    elseif k == 44
        speed["bias"] = -20.0
    elseif k == 46
        speed["bias"] = 0.5
    end
    return case, dp, parts
end

function compare(k, solver)
    case, dp, parts = pump_case(k, solver)
    passive = run_case(case)
    parts["machine"]["energy_model"] = "simscape_r2026a"
    result = run_case(case)
    y = result.outputs["net"]
    base = passive.outputs["net"]
    file = "simscape_lib_fluid_systems_centrifugal_h_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (4, 101)
    @test size(ref) == (5, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    speed = vec(result.outputs["speed"])
    for (i, signal) in enumerate(("q", "mdot", "torque", "dp"))
        target = ref[i + 1, :]
        if k == 42 && i == 3
            # Δp=0에서 R2026a가 한 번 반대쪽 토크를 고른다. 실제 차이도 명시적으로 검사한다.
            delta = abs.(y[i, :] - target)
            println("ZERO_HEAD $solver maximum=$(maximum(delta)) time=$(result.t[argmax(delta)])")
            @test findall(>(1e-7), delta) == [35]
            @test target[35] ≈ 0.1
            @test result.t[35] ≈ 0.34
            @test y[i, 35] ≈ 1.98740007458 rtol=1e-10
            @test maximum(min.(delta, abs.(target .- 0.1))) < 1e-7
        elseif maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, y[i, :] - target) / maximum(abs, target)
            println("CENTRIFUGAL_H $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    rho = parts["fluid"]["density"]
    @test maximum(abs, y[2, :] - rho .* y[1, :]) < 1e-12
    @test base[[1, 2, 4], :] ≈ y[[1, 2, 4], :] rtol=1e-10
    reference_power = ref[2, :] .* ref[5, :] + ref[4, :] .* speed
    passive_power = base[1, :] .* base[4, :] + base[3, :] .* speed
    @test minimum(passive_power) >= -1e-8
    if k in (15, 42)
        @test minimum(reference_power) < -18
    end
    if 34 <= k <= 36
        @test maximum(abs, dp .- y[4, :] - 3e7 .* y[1, :]) < 1e-6
    end
end

@testset "503n 구형 유압 원심 펌프" begin
    for solver in ("dense", "sparse"), k in 1:46
        @testset "$solver $k" begin
            compare(k, solver)
        end
        flush(stdout)
    end
end

end
