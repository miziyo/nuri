# 503o 제어 압력의 완만한 전이, 역회전, 역압 및 지연을 R2026a와 대조한다.
module PressureCompensatedPumpILBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function pump_case(k, solver)
    name = "pressure_compensated_pump_il.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    speed, control, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    machine = parts["machine"]
    pressure = (0, 9e6, 9988000, 9994000, 9997000, 9999000, 1e7, 10001000, 10003000, 10006000, 10012000,
        10150000, 10300000, 10450000, 10588000, 10594000, 10597000, 10599000, 10600000, 10601000, 10603000,
        10606000, 10612000, 11e6, 12e6, 10300000, 10300000, 10300000, 10300000, 10300000, 10300000,
        1e7, 1e7, 10300000, 10300000, 3250000, 10300000, 10300000, 10300000, 10300000, 1e7, 10600000,
        10300000, 10300000, 10300000, 10300000)[k]
    control["bias"] = pressure
    control["amplitude"] = k <= 36 ? 0.0 : 5e5
    machine["displacement_dynamics"] = k >= 40
    machine["p_control"] = pressure
    if k in (26, 28)
        speed["value"] = -120.0
    elseif k == 29
        speed["value"] = 0.0
    elseif k == 30
        parts["return"]["reservoir_pressure"] = 3e6
    elseif k == 31
        parts["properties"]["rho_L_atm"] = 980.0
    elseif k == 34
        machine["displacement_min"] = 10e-6 / (2π)
        machine["displacement_max"] = 20e-6 / (2π)
    elseif k == 35
        machine["displacement_min"] = 2.5e-6 / (2π)
        machine["displacement_max"] = 10e-6 / (2π)
        machine["no_load_torque"] = 1.0
    elseif k == 36
        machine["p_set_differential"] = 3e6
        machine["p_range"] = 5e5
        machine["displacement_nominal"] = 25e-6 / (2π)
        machine["omega_nominal"] = 1500π / 30
        machine["p_nominal"] = 8e6
        machine["vol_eff_nominal"] = 0.8
        machine["mech_eff_nominal"] = 0.9
    end
    if k in (27, 28)
        parts["supply"]["reservoir_pressure"] = 7e6
        parts["return"]["reservoir_pressure"] = 3e6
    end
    if k >= 40
        machine["tau"] = (0.1, 0.1, 0.1, 0.02, 0.5, 0.05, 0.1)[k - 39]
    end
    if k in (32, 39, 46)
        machine["smoothing_factor"] = 0.0
    elseif k in (33, 38, 45)
        machine["smoothing_factor"] = 0.2
    end
    return case, machine
end

function compare(k, solver)
    case, machine = pump_case(k, solver)
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_pressure_compensated_il_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (2, 101)
    @test size(ref) == (3, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(("mdot_A", "torque_R"))
        target = ref[i + 1, :]
        if maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, y[i, :] - target) / maximum(abs, target)
            println("COMPENSATED_IL $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    if k >= 40
        # τ dz/dt + z = p₀ + A sin(ωt), z(0) = p₀의 닫힌 해로도 대조한다.
        tau = machine["tau"]
        phase = 2π * tau
        tone = sin.(2π .* result.t) .- phase .* (cos.(2π .* result.t) .- exp.(-result.t ./ tau))
        pressure = machine["p_control"] .+ 5e5 .* tone ./ (1 + phase^2)
        pump = PressureCompensatedPumpIL(; smoothing_factor=get(machine, "smoothing_factor", 0.01))
        delivery = [NuriNetwork.compensated_displacement_il(pump, p) for p in pressure]
        @test maximum(abs, y[2, :] - delivery * (4e6 / 0.88)) < 1e-7
    end
end

@testset "503o 등온 액체 압력 보상 펌프" begin
    for solver in ("dense", "sparse"), k in 1:46
        @testset "$solver $k" begin
            compare(k, solver)
        end
        flush(stdout)
    end
end

end
