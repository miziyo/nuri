# 503l 조절 폭의 경계 1 Pa 양쪽과 역방향 동력 전달을 따로 검증한다.
module PressureCompensatedPumpHBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function pump_case(k, solver)
    name = "variable_displacement_pressure_compensated_pump_h.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    speed, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    pump = parts["machine"]
    dp = (0, 5e6, 9999999, 1e7, 10000001, 10150000, 10300000, 10450000, 10599999, 10600000,
        10600001, 12e6, -5e6, 5e6, 1e7, 5e6, 3e6, 3250000, 4e6, 5e6, 10300000, 9e6, 1e7, 11e6)[k]
    speed["bias"] = (188, 188, 188, 188, 188, 188, 188, 188, 188, 188, 188, 188, 188, -188,
        0, 100, 80, 80, 80, 0, 0, 188, 188, 188)[k]
    parts["high"]["commanded_pressure"] = 1e5 + max(0, dp)
    parts["low"]["commanded_pressure"] = 1e5 - min(0, dp)
    if k == 16
        parts["fluid"]["density"] = 870.0
        parts["fluid"]["viscosity_kin"] = 30e-6
    elseif k in (17, 18, 19)
        pump["D_max"] = 3.6e-6
        pump["pr_set"] = 3e6
        pump["pr_reg"] = 5e5
        pump["efficiency_vol"] = 0.93
        pump["efficiency_tot"] = 0.8
        pump["w_nominal"] = 120.0
        pump["pr_nominal"] = 3e6
        pump["dens_nominal"] = 850.0
        pump["visc_nominal"] = 12e-6
    elseif k in (20, 21)
        speed["amplitude"] = 180.0
    elseif k >= 22
        parts["meter"]["nodes"][2] = "line"
        push!(net["component"], Dict{String,Any}("name" => "loss", "type" => "linear_hydraulic_resistance",
            "nodes" => ["line", "p"], "resistance" => 2e9))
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
    file = "simscape_lib_fluid_systems_pressure_compensated_h_$(lpad(k, 2, '0')).csv"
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
            println("COMPENSATED_H $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    rho = parts["fluid"]["density"]
    @test maximum(abs, y[2, :] - rho .* y[1, :]) < 1e-12
    @test base[[1, 2, 4], :] ≈ y[[1, 2, 4], :] rtol=1e-10
    speed = vec(result.outputs["speed"])
    reference_power = ref[2, :] .* ref[5, :] + ref[4, :] .* speed
    compatibility_power = y[1, :] .* y[4, :] + y[3, :] .* speed
    passive_power = base[1, :] .* base[4, :] + base[3, :] .* speed
    @test minimum(passive_power) >= -1e-8
    @test maximum(abs, reference_power - compatibility_power) < 1e-6
    if k in (13, 14, 20)
        println("POWER_H $solver $k R2026a=$(minimum(reference_power)) passive=$(minimum(passive_power))")
        @test minimum(reference_power) < -200
    elseif k ∉ (15, 21)
        @test maximum(abs, y[3, :] - base[3, :]) < 1e-8
    end
    if k >= 22
        @test maximum(abs, dp .- y[4, :] - 2e9 .* y[1, :]) < 1e-6
    end
end

@testset "503l 구형 유압 압력 보상 펌프" begin
    for solver in ("dense", "sparse"), k in 1:24
        @testset "$solver $k" begin
            compare(k, solver)
        end
        flush(stdout)
    end
end

end
